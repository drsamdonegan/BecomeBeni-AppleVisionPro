"""Offline comparisons cannot repair missing pictures or change registration."""
import json

import pytest

pytest.importorskip("cv2")
np = pytest.importorskip("numpy")

from benibridge.pose_audit import (best_possible, compare_turns, coverage, receiver_gaps,
                                    scene_support, stage_times, timing_limits)


def test_scene_agreement_preserves_method_boundaries_and_excludes_unconfirmed_angles():
    live = dict(columns=["receipt_s", "pan_deg", "inliers", "scene_matches", "sectors", "method"],
                samples=[[0., -.03, 18, 20, 6, "flow"], [.2, None, 0, 500, 0, "flow"],
                         [.9, .01, 20, 20, 9, "flow"], [1., 2., 2, 5, 1, "flow"],
                         [4., .02, 150, 200, 8, "compact"], [6., .01, 30, 40, 10, "flow"]])
    first, second = scene_support(live, [(0., 1.), (4., 34.)])
    assert first["confirmed"] == 2 and first["max_abs_pan_deg"] == .03
    flow = first["methods"]["flow"]
    assert flow["minimum_pct"] == flow["early"]["median_pct"] == 90.
    assert flow["late"]["median_pct"] == 100. and flow["weakest_s"] == 0
    assert second["methods"]["compact"]["late"] == {"count": 0, "median_pct": None}
    assert second["methods"]["flow"]["count"] == 1
    live["samples"][0][2] = 21
    with pytest.raises(ValueError):
        scene_support(live, [(0., 1.)])


def example():
    # The chart became visible before the room acquired its reference.
    samples = []
    optical = []
    for i in range(241):
        t = i/40
        angle = float(np.interp(t, [0, 1, 2, 3, 4, 5, 5.5, 6], [0, 0, 5, 5, -4, -4, 0, 0]))
        samples.append(dict(s=round(t, 6), chart=angle))
        optical.append(dict(s=t, room=angle+.1 if i >= 20 else None))
    return dict(samples=samples, motion_authorized=False,
                registration=dict(preflight_within_limit=False)), optical


def test_preserves_opening_failure_and_measures_lag_on_same_windows():
    chart, optical = example()
    result = compare_turns(chart, optical)
    assert not result["preflight_within_limit"]
    assert not result["full_clip"]["accepted"]
    assert result["after_acquisition"]["accepted"]
    assert result["paired"] == 221 and result["first_pair_s"] == .5
    assert result["p95_deg"] == .1
    lag = result["held_angle"]
    assert [r["median_age_ms"] for r in lag] == [0., 25., 50., 75., 100.]
    assert {r["pairs"] for r in lag} == {217}
    assert lag[0]["worst_deg"] == .1 and lag[-1]["worst_deg"] == 1.
    chart["samples"][42]["chart"] = None
    assert {r["pairs"] for r in compare_turns(chart, optical)["held_angle"]} == {212}
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize("corruption", ["reordered", "offset", "missing", "infinite", "failure"])
def test_bad_turn_alignment_fails_closed(corruption):
    chart, optical = example()
    if corruption == "reordered":
        optical.reverse()
    elif corruption == "offset":
        optical[7]["s"] += .002
    elif corruption == "missing":
        optical.pop()
    elif corruption == "infinite":
        optical[114]["room"] = float("inf")
    else:
        chart["failure"] = "truncated"
    with pytest.raises(ValueError):
        compare_turns(chart, optical)


def test_zero_cost_floor_keeps_real_skips_and_excludes_deliberate_pause():
    live = dict(complete=True, motion_authorized=False, stats=dict(expiry_ms=120),
                columns=["receipt_s", "processing_ms", "pan_deg"], estimator="example",
                samples=[[0., 3., 0.], [.111, 10., .1], [.16, 3., None], [.231, 6., 0.],
                         [1.1, 5., 0.], [1.15, 4., 0.]])
    result = timing_limits(live, [(0., .5), (1., 1.5)])
    assert result["intervals"] == 3
    assert [h["total_ms"] for h in result["coverage_by_hold"]] == [500., 500.]
    assert sum(h["unavailable_ms"] for h in result["coverage_by_hold"]) == result["coverage"]["unavailable_ms"]
    assert result["fixed_selection"][0] == dict(cap_ms=None, expiries=2, over_ms=7.)
    assert result["fixed_selection"][-1] == dict(cap_ms=0, expiries=1, over_ms=0.)
    live["complete"] = False
    with pytest.raises(ValueError):
        timing_limits(live, [(0., .5)])


def test_coverage_clips_edges_and_stops_on_early_rejection():
    # First fix is available at 10 ms, cleared at 40 ms. Second fix
    # arrives before hold two and expires 100 ms into it.
    samples = [[0., 1., 10.], [.03, None, 10.], [.98, 1., 10.]]
    result = coverage(samples, ["receipt_s", "pan_deg", "processing_ms"],
                      [(0., .2), (1., 1.2)])
    assert result["total_ms"] == 400. and result["unavailable_ms"] == 270.
    assert result["by_age"][-1]["percent"] == 32.5
    assert result["by_age"][1]["available_ms"] == 60.
    assert [x["longest_ms"] for x in result["continuous"]] == [30., 100.]
    samples[0][-1] = 50.
    with pytest.raises(ValueError):
        coverage(samples, ["receipt_s", "pan_deg", "processing_ms"], [(0., .2)])


def test_strict_continuity_counts_exact_expiry_and_covers_both_window_edges():
    cols = ["receipt_s", "pan_deg", "processing_ms"]
    rows = [[.0, 0., 2.], [.1, 0., 20.], [.18, 0., 7.]]
    span = coverage(rows, cols, [(.01, .3)])["continuous"][0]
    assert span["runs"] == 2 and not span["uninterrupted"]
    rows[1][2] = 19.9
    span = coverage(rows, cols, [(.01, .3)])["continuous"][0]
    assert span["uninterrupted"] and span["longest_ms"] == 290.
    assert not coverage(rows, cols, [(.01, .301)])["continuous"][0]["uninterrupted"]


def test_stage_times_require_matching_timestamps_and_image_identity():
    trial = dict(decoded=3, columns=["receipt_s", "access_unit", "pan_deg", "processing_ms", "method"],
                 samples=[[0., 1, 0., 8., "compact"], [.035, 3, .02, 10., "compact"]],
                 input_columns=["access_unit", "receipt_us", "decode_us", "superseded",
                                "worker_start_us", "worker_done_us"],
                 input_trace=[[1, 0, 1000, False, 3000, 8300], [2, 17000, 4000, True, None, None],
                              [3, 35000, 2000, False, 4000, 10500]])
    metrics = stage_times(trial, [(0., 1.)])["compact"]
    assert metrics["count"] == 2 and metrics["decode_ms"]["median"] == 1.5
    assert metrics["wait_ms"]["median"] == 2. and metrics["fit_and_checks_ms"]["median"] == 5.5
    assert metrics["after_fit_ms"]["median"] == .4
    trial["decode_queue_us"] = [500, 0, 1500]
    queued = stage_times(trial, [(0., 1.)])["compact"]
    assert queued["before_decode_ms"]["median"] == 1.
    assert queued["decode_ms"]["median"] == .5
    trial["decode_queue_us"] = [500, 0, 2100]
    with pytest.raises(ValueError):
        stage_times(trial, [(0., 1.)])
    trial.pop("decode_queue_us")
    # At a 33.333 ms budget the superseded input at 17 ms can cover
    # the interval until the third one becomes available at 37 ms.
    ceiling = best_possible(trial, [(0., .05)])
    assert ceiling["by_age"][0]["available_ms"] == 49.
    assert best_possible({}, [(0., 1.)]) is None
    trial["samples"][1][1] = 2
    with pytest.raises(ValueError):
        stage_times(trial, [(0., 1.)])
    trial["decoded"] += 1
    with pytest.raises(ValueError):
        best_possible(trial, [(0., 1.)])


def test_packet_silence_is_not_inferred_from_image_delays():
    from benibridge.receive_timing import ReceiveTiming
    timing = ReceiveTiming()
    timing.packet(0, 0, 0, 1, 0)
    timing.packet(150_000_000, 150_000_000, 150_100_000, 2, 0)
    timing.packet(160_000_000, 300_000_000, 300_100_000, 3, 0)
    timing.packet(None, 450_000_000, 450_100_000, 4, 0)
    live = dict(input_columns=["access_unit", "receipt_us", "decode_us", "superseded",
                               "worker_start_us", "worker_done_us"],
                decoded=4, receiver=timing.report(),
                input_trace=[[i+1, i*150000, 1, False, 1, 2] for i in range(4)])
    gaps = receiver_gaps(live, [(0., 1.)])
    assert gaps["input_gaps"] == 3 and gaps["packet_gaps"] == 1
    assert gaps["events"][-1]["release"]["max_kernel_gap_us"] is None
    assert receiver_gaps(live, [(0., .1), (.44, .5)])["input_gaps"] == 0


def test_expiries_trace_the_first_input_including_a_superseded_picture():
    from benibridge.receive_timing import ReceiveTiming
    timing = ReceiveTiming()
    stamps = [0, 110000, 240000, 340000, 371000]
    for i, t in enumerate(stamps, 1):
        timing.packet(t*1000, t*1000, t*1000, i, 0)
    live = dict(input_columns=["access_unit", "receipt_us", "decode_us", "superseded",
                               "worker_start_us", "worker_done_us"],
                decoded=len(stamps), receiver=timing.report(),
                input_trace=[[i+1, t, 10000, i == 3, None, None] for i, t in enumerate(stamps)],
                columns=["receipt_s", "access_unit"], samples=[[0., 1], [.11, 2], [.24, 3], [.371, 5]],
                confirmed_holds=[dict(expiry_events=[dict(after_s=t, age_ms=145.)
                                                       for t in (0., .11, .24)])])
    result = receiver_gaps(live, [(0., .4)])
    assert result["packet_gaps"] == 1
    paths = result["expiry_paths"]
    assert [p["deadline_stage"] for p in paths] == [
        "decode queue or decoder", "awaiting picture", "after decode"]
    assert paths[0]["restart"] is None and paths[0]["first_decoded_ms"] == 120.
    assert paths[-1]["superseded"] and paths[-1]["release"]["first_unit"] == 4
    live["restart_units"] = [2]
    assert receiver_gaps(live, [(0., .1)])["expiry_paths"][0]["restart"] is True
