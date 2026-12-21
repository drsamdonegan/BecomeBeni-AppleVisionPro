"""Live room readout must obey frame, status and freshness policy independently."""
import json

import pytest

pytest.importorskip("nebi")
pytest.importorskip("av")
np = pytest.importorskip("numpy")
cv = pytest.importorskip("cv2")

from test_gimbal import LENS, panel, status
from test_live_pose import AXIS, fresh, scene
from benibridge import check_live_pose as check
from benibridge.live_room import FlowTracker, LandmarkTracker, LatestTracker, timing
from benibridge.room_tracker import RoomTracker
from benibridge.scene_pan import SceneEstimate


PIVOT = (0., 0., -1.)
IMAGE = scene(182)
DIRECT = SceneEstimate(.01, 100, 99, 8, .02, .012)


def test_latest_preserves_status_format_and_picture_order_during_a_burst():
    from threading import Event
    from types import SimpleNamespace
    started, finished = Event(), Event()
    received = []

    def picture(gray, stamp, index):
        received.append((gray, stamp, index))
        if index == 1:
            started.set()
            assert finished.wait(2.)

    trial = SimpleNamespace(latest=True, failure=None, stopped=lambda: False, picture=picture,
                            observe=lambda topic, payload, stamp: received.append((topic, stamp)),
                            dimensions=lambda *args: received.append(args))
    with check.LiveWorker(trial) as live:
        live.picture_id = lambda: i
        i = 1
        live.picture("first", 1.)
        assert started.wait(2.)
        for i in range(2, 102):
            if i == 7:
                live.observe(check.ROBOT, b"test", 1.0065)
            if i == 50:
                live.dimensions((960, 720), 1.05, i)
            live.picture(str(i), 1.+i/1000.)
        assert len(live.events) == 3
        finished.set()
    assert not trial.failure and live.skipped == 99 and live.busy_ids == set(range(2, 101))
    assert set(live.work_times) == {1, 101}
    assert received == [("first", 1., 1), (check.ROBOT, 1.0065), ((960, 720), 1.05, 50),
                        ("101", 1.101, 101)]


def test_numeric_input_trace_keeps_skipped_picture_time_and_no_pixels():
    trial = check.Trial(panel(), LENS, AXIS, latest=True, pivot=PIVOT)
    trial.start = 20.
    decoded = [(6, 19.99, .003), (7, 20., .002)]
    report = trial.report(decoded, {6}, {7: (20.005, 20.012)})
    assert report["input_trace"] == [[6, -10000, 3000, True, None, None],
                                     [7, 0, 2000, False, 5000, 12000]]
    json.dumps(report, allow_nan=False)


def test_latest_keeps_distinct_receipts_when_one_packet_releases_multiple_frames():
    now = [10.]
    trial = check.Trial(panel(), LENS, AXIS, lambda: now[0], latest=True, pivot=PIVOT)
    trial.start = 1.
    trial.picture(IMAGE, 10., 4)
    now[0] += .001
    trial.picture(IMAGE, 10.000003, 5)
    assert [s[0] for s in trial.rows] == [9., 9.000003]


def test_sustained_hold_retains_early_gaps_and_fails_for_one_late_replacement():
    trial = check.Trial(panel(), LENS, AXIS, sustain=True, pivot=PIVOT)
    trial.start = 0.
    assert trial.latest and trial.end == 40.1
    trial.done = True
    for i in range(802):
        t = i/20
        hidden = 8 <= t < 9.6
        if i in (40, 41):
            continue
        trial.rows.append([t, i, None if hidden else .01, *([None]*5), 5., not hidden,
                           "Picture withheld" if hidden else None, *([None]*6)])
    result = trial.report()
    assert result["stats"]["sustained_check"]
    assert len(result["stats"]["interruptions"]) == 1
    assert check.conclusion(result["stats"], None) == "PASS · Static with gaps"
    assert result["coverage"]["continuous"][1]["longest_ms"] == 30000.
    # The old stationary criterion accepts a 150 ms gap beyond 18 s.
    # This one dropout must still fail the 30 s continuity test.
    trial.rows = [r for r in trial.rows if r[1] not in (555, 556)]
    trial.scene_diagnostics = [[30., 600, None, None, "No scene detail"]]
    result = trial.report()
    final = result["scene_match_holds"][-1]
    assert final["pictures"] == 598 and final["matches"] == 597
    assert result["stats"]["stationary_check"] and not result["stats"]["sustained_check"]
    assert not result["coverage"]["continuous"][1]["uninterrupted"]
    assert check.conclusion(result["stats"], None).startswith("FAIL")
    trial.failure = "Operator stopped"
    assert not trial.report()["stats"]["stationary_check"]


def test_compact_uses_current_pixels_with_changed_exposure_then_falls_back_on_turn():
    tracker = LatestTracker(LENS, AXIS, PIVOT)
    bright = cv.add(IMAGE, 7)
    methods = []
    for i in range(47):
        angle = .12 if i % 2 else -.12
        r = cv.Rodrigues(np.radians([0., angle if i >= 24 else 0., 0.]))[0]
        gray = cv.warpPerspective(bright if i else IMAGE, LENS.k @ r.T @ np.linalg.inv(LENS.k), (960, 720))
        value = tracker.update(fresh(gray, i), i, i/20, i/20+.01)
        if i >= 24:
            assert value.pan == pytest.approx(angle, abs=.02)
            methods.append(tracker.method)
    assert methods.count("compact") >= 16
    assert all("direct" in methods[i:i+10] for i in range(len(methods)-9))
    assert not tracker.model.landmarks.window and not tracker.model.landmarks.recent
    turn = cv.Rodrigues(np.radians([0., 3., 0.]))[0]
    moved = cv.warpPerspective(IMAGE, LENS.k @ turn.T @ np.linalg.inv(LENS.k), (960, 720))
    assert tracker.update(moved, 47, 2.35, 2.36).pan == pytest.approx(3., abs=.05)
    assert tracker.method == "direct" and not tracker.near_start
    assert tracker.update(moved, 48, 2.4, 2.41) is None
    assert tracker.update(fresh(IMAGE, 49), 49, 2.45, 2.58) is None
    assert tracker.current is None
    for i in range(50, 53):
        reading = tracker.update(fresh(IMAGE, i), i, i/20, i/20+.01)
        assert (reading is None) == (i < 52)
        assert tracker.method == "direct"
    assert tracker.update(scene(994), 53, 2.65, 2.66) is None
    assert not tracker.near_start and not tracker.current


def test_latest_never_compacts_while_status_is_blocked_or_depth_is_available(monkeypatch):
    tracker = LatestTracker(LENS, AXIS, PIVOT)
    for i in range(27):
        tracker.update(fresh(IMAGE, i), i, i/20, i/20+.01)
    assert tracker.method == "compact"
    monkeypatch.setattr(tracker.model, "compact", lambda _: pytest.fail("invalid compact attempt"))
    tracker.model.landmarks.depths = {1: .02}
    tracker.update(fresh(IMAGE, 27), 27, 1.35, 1.36)
    assert tracker.method == "direct"
    tracker.model.landmarks.depths.clear()
    tracker.diagnostic_only = True
    tracker.update(fresh(IMAGE, 28), 28, 1.4, 1.41)
    assert tracker.method == "direct" and tracker.model.stamp is None


def acquire_flow():
    tracker = FlowTracker(LENS, AXIS, PIVOT)
    for i in range(27):
        tracker.update(fresh(IMAGE, i), i, i/20, i/20+.01)
    assert tracker.method == "compact" and not tracker.local_checks["flow matched"]
    return tracker


def test_delayed_flow_uses_current_pixels_keeps_full_audits_and_rejects_repeats():
    tracker = acquire_flow()
    original = tracker.model.reference
    methods = []
    stamp = 1.30
    for i in range(27, 49):
        angle = .022 if i % 2 else -.022
        rotation = cv.Rodrigues(np.radians([0., angle, 0.]))[0]
        gray = cv.warpPerspective(IMAGE, LENS.k @ rotation.T @ np.linalg.inv(LENS.k), (960, 720))
        stamp += .113
        reading = tracker.update(gray, i, stamp, stamp+.002)
        assert reading.frame == i and reading.received == stamp
        assert reading.pan == pytest.approx(angle, abs=.009)
        methods.append(tracker.method)
        if tracker.method == "flow":
            assert tracker.model.stamp is None
            assert not tracker.model.landmarks.window and not tracker.model.landmarks.depths
    assert methods.count("flow") >= 18
    assert all("direct" in methods[i:i+10] for i in range(len(methods)-9))
    assert tracker.latest(stamp+.121) is None
    assert tracker.update(gray, 49, stamp+.1, stamp+.101) is None
    assert tracker.current is None and tracker.method is None
    assert tracker.model.reference is original


def test_delayed_turn_falls_back_on_the_same_picture_and_blackout_requires_confirmation():
    tracker = acquire_flow()
    ref = tracker.model.reference
    rotation = cv.Rodrigues(np.radians([0., 3., 0.]))[0]
    moved = cv.warpPerspective(IMAGE, LENS.k @ rotation.T @ np.linalg.inv(LENS.k), (960, 720))
    value = tracker.update(moved, 27, 1.4, 1.41)
    assert tracker.method == "direct" and value.pan == pytest.approx(3., abs=.05)
    assert tracker.local_checks["flow fallback · Scene changed"] == 1
    assert tracker.update(np.zeros_like(IMAGE), 28, 1.5, 1.51) is None
    for i in range(3):
        stamp = 1.6+.1*i
        reading = tracker.update(fresh(IMAGE, i), 29+i, stamp, stamp+.01)
        assert (reading is None) == (i < 2)
        assert tracker.method == "direct"
    assert tracker.model.reference is ref


@pytest.mark.parametrize("reason", ["status", "depth", "gap", "stale"])
def test_flow_never_bypasses_confirmation_status_or_freshness(monkeypatch, reason):
    tracker = acquire_flow()
    monkeypatch.setattr(tracker.model, "flow", lambda _: pytest.fail("flow was ineligible"))
    if reason == "depth":
        tracker.model.landmarks.depths = {1: .02}
    tracker.diagnostic_only = reason == "status"
    stamp = 1.421 if reason == "gap" else 1.41
    value = tracker.update(fresh(IMAGE, 27), 27, stamp, stamp+(.121 if reason == "stale" else .002))
    if reason in ("stale", "gap"):
        assert value is None and tracker.current is None
    else:
        assert tracker.method == "direct"


def test_flow_needs_both_sets_of_distributed_tracks(monkeypatch):
    m = acquire_flow().model
    real = cv.calcOpticalFlowPyrLK

    def missing(*args, **kwargs):
        moved, valid, err = real(*args, **kwargs)
        valid[:m.split] = 0
        return moved, valid, err

    monkeypatch.setattr(cv, "calcOpticalFlowPyrLK", missing)
    assert m.flow(IMAGE) is None and m.issue == "Uncertain opening flow"
    m.flow_points = None
    assert m.flow(IMAGE) is None and m.issue == "Insufficient opening features"


def test_small_foreground_motion_does_not_drag_the_camera_estimate():
    tracker = acquire_flow()
    for i in range(20):
        gray = IMAGE.copy()
        left = 290 + 15*i
        gray[320:400, left:left+80] = IMAGE[120:200, 530:610]
        stamp = 1.4 + .1*i
        value = tracker.update(gray, 27+i, stamp, stamp+.003)
        assert value is not None and value.frame == 27+i and abs(value.pan) < .05
    assert tracker.local_checks["flow fallback · Scene changed"] > 0


@pytest.mark.parametrize("quick", [False, True])
def test_real_matcher_reacquires_the_original_direction_after_a_blackout(quick):
    tracker = LandmarkTracker(LENS, AXIS, PIVOT, quick=quick)
    for i in range(28):
        tracker.update(fresh(IMAGE, i), i, i/20, i/20+.01)
    assert tracker.current is not None and tracker.method == ("local" if quick else "direct")
    reference = tracker.model.reference
    turn = cv.Rodrigues(np.radians([0., 3., 0.]))[0]
    moved = cv.warpPerspective(IMAGE, LENS.k @ turn.T @ np.linalg.inv(LENS.k), (960, 720))
    assert tracker.update(moved, 28, 1.4, 1.41).pan == pytest.approx(3., abs=.05)
    assert tracker.method == "direct"
    assert tracker.update(np.zeros_like(IMAGE), 29, 1.45, 1.46) is None
    assert not tracker.model.landmarks.recent
    for i in range(30, 33):
        reading = tracker.update(fresh(moved, i), i, i/20, i/20+.01)
        assert (reading is None) == (i < 32)
    assert reading.pan == pytest.approx(3., abs=.05)
    assert tracker.model.reference is reference


def test_quick_path_measures_current_pixels_and_regularly_rechecks_the_whole_scene():
    tracker = LandmarkTracker(LENS, AXIS, PIVOT, quick=True)
    methods = []
    for i in range(60):
        angle = .01 if i % 2 else -.01
        r = cv.Rodrigues(np.radians([0., angle if i >= 24 else 0., 0.]))[0]
        gray = cv.warpPerspective(IMAGE, LENS.k @ r.T @ np.linalg.inv(LENS.k), (960, 720))
        reading = tracker.update(fresh(gray, i), i, i/20, i/20+.008)
        if i >= 24:
            assert reading.pan == pytest.approx(angle, abs=.005)
            methods.append(tracker.method)
    assert methods.count("local") > 25
    assert tracker.local_checks["matched"] == methods.count("local")
    assert all("direct" in methods[i:i+10] for i in range(len(methods)-9))
    assert not tracker.model.landmarks.window and not tracker.model.landmarks.depths
    assert not tracker.update(scene(991), 60, 3., 3.01)
    assert tracker.local_checks["mean image change"] == 1
    assert not tracker.current and not tracker.method


def make_trial(monkeypatch):
    now = [0.]
    trial = check.Trial(panel(), LENS, AXIS, lambda: now[0]+.01, landmarks=True, pivot=PIVOT)
    assert trial.scene and isinstance(trial.tracker, LandmarkTracker)
    assert type(trial.tracker.model) is RoomTracker
    monkeypatch.setattr(trial.tracker.model, "update", lambda _: DIRECT)
    for i in range(30):
        now[0] = i*.05
        status(trial, now[0])
        trial.picture(fresh(IMAGE, i), now[0])
    assert trial.start is not None and trial.tracker.latest(1.46)
    return trial, now


def recover(monkeypatch, model, witness=False):
    def update(_):
        model.issue = "Nearby scene or inconsistent depth"
        if model.stamp is not None:
            model.recovery = dict(pan_deg=2.9, matches=321, inliers=300, sectors=7,
                                  held_out_p90_deg=.05, pivot_pan_deg=2.99,
                                  witness={"reference_s": 1.4} if witness else None)
        return None
    monkeypatch.setattr(model, "update", update)


@pytest.mark.parametrize("witness,method", [(False, "landmarks"), (True, "two_views")])
def test_secondary_readings_have_current_identity_and_expire(monkeypatch, witness, method):
    trial, now = make_trial(monkeypatch)
    tracker = trial.tracker
    recover(monkeypatch, tracker.model, witness)
    now[0] = 1.50
    status(trial, now[0])
    trial.picture(fresh(IMAGE, 30), now[0], 31)
    value = tracker.latest(1.51)
    assert value.received == 1.50 and value.frame == 31 and value.pan == 2.9
    assert tracker.latest(1.621) is None
    assert trial.rows[-1][-1] == method
    now[0] = 1.55
    trial.picture(fresh(IMAGE, 30), now[0], 32)
    assert tracker.latest(1.56) is None and tracker.method is None
    assert trial.rows[-1][2] is None and trial.rows[-1][-1] is None
    result = trial.report()
    assert result["published_methods"][method] == 1
    assert len(result["columns"]) == len(result["samples"][-1])
    assert not result["motion_authorized"] and not result["motion_tested"]
    json.dumps(result, allow_nan=False)


def test_status_block_cannot_train_or_publish_a_matching_recovery(monkeypatch):
    trial, now = make_trial(monkeypatch)
    tracker = trial.tracker
    recover(monkeypatch, tracker.model)
    for i in range(30, 37):
        now[0] = i*.05
        status(trial, now[0], velocity=1 if i == 30 else 0)
        trial.picture(fresh(IMAGE, i), now[0])
        if i == 30:
            assert tracker.model.stamp is None and tracker.current is None
    assert all(r[2] is None for r in trial.rows if 31 <= r[1] <= 35)
    assert trial.rows[-1][2] == 2.9
    assert trial.speed_events == 1


@pytest.mark.parametrize("delay,status_age", [(.14, .01), (.05, .22)])
def test_late_picture_or_status_expiring_during_fit_cannot_seed_depth(monkeypatch, delay, status_age):
    trial, now = make_trial(monkeypatch)
    tracker = trial.tracker
    now[0] = 2.
    status(trial, 2.-status_age)
    def slow(_):
        bank = tracker.model.landmarks
        bank.summary = dict(start=1.5, end=2.)
        bank.depths = {3: .05}
        now[0] += delay
        return DIRECT
    monkeypatch.setattr(tracker.model, "update", slow)
    trial.picture(fresh(IMAGE, 31), 2.)
    assert trial.rows[-1][2] is None and not trial.rows[-1][9]
    assert tracker.model.landmarks.summary is None and not tracker.model.landmarks.depths
    assert not tracker.model.landmarks.recent


def test_confirmed_timing_includes_processing_and_omits_planned_pause():
    def row(t, pan, ms):
        return [t, 1, pan, *([None]*5), ms]
    rows = [row(.1, .2, 4.), row(.15, None, 6.), row(.21, .1, 17.),
            row(8.5, None, 0.), row(10.2, .1, 2.)]
    first, second = timing(rows, check.HOLDS)
    assert first["max_age_at_replacement_ms"] == 127.
    assert first["expired_before_replacement"] == 1 and first["rejected"] == 1
    assert first["over_expiry_ms"] == 7.
    assert first["expiry_events"] == [dict(after_s=.1, age_ms=127., expired_during_processing=True,
                                           next_selected_ms=50., additional_wait_ms=60.,
                                           replacement_processing_ms=17.)]
    assert "gaps" in check.conclusion(dict(stationary_check=True, interruptions=[],
                                          expired_before_replacement=1), None)
    assert second["published"] == 1 and second["expired_before_replacement"] is None


def test_expiry_accounts_for_busy_and_cadence_only_with_complete_input_trace():
    rows = [[t, i, pan, *([None]*5), ms] for t, i, pan, ms in
            [(.1, 5, 0., 12.), (.221, 8, None, 15.), (.29, 9, 0., 19.)]]
    decoded = [(5, 2., .004), (6, 2.01, .003), (7, 2.02, .003),
               (8, 2.121, .002), (9, 2.19, .005)]
    event, = timing(rows, check.HOLDS, decoded, {7})[0]["expiry_events"]
    assert event["skipped_busy"] == event["skipped_cadence"] == 1
    assert event["max_input_gap_ms"] == 101. and event["replacement_decode_ms"] == 5.
    assert event["age_ms"] == 209. and not event["expired_during_processing"]
    assert event["next_selected_ms"] == 121. and event["additional_wait_ms"] == 69.
    incomplete, = timing(rows, check.HOLDS, decoded[:1]+decoded[2:], {7})[0]["expiry_events"]
    assert "skipped_busy" not in incomplete and "max_input_gap_ms" not in incomplete
    json.dumps(event, allow_nan=False)
