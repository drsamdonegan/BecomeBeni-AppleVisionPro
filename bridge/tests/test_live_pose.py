"""Optical measurement and invalidation with known rendered camera rotations."""
import json
import sys

import pytest

pytest.importorskip("av")
pytest.importorskip("nebi")
np = pytest.importorskip("numpy")
pytest.importorskip("cv2")

from test_gimbal import LENS, image, panel, status
from benibridge import check_live_pose as check
from benibridge.feedback import ROBOT
from benibridge.live_pose import ChartTracker
from benibridge.scene_pan import ScenePan
import cv2 as cv

AXIS = (0., 1., 0.)


def fresh(gray, i):
    sample = gray.copy()
    sample[0, :2] = [i % 256, i // 256]
    return sample


def acquire():
    tracker = ChartTracker(LENS, AXIS)
    gray = image()
    for i in range(30):
        tracker.update(fresh(gray, i), i, i*.05, i*.05+.01)
    assert tracker.latest(1.48).pan == pytest.approx(0., abs=.01)
    return tracker, gray


def test_independent_per_picture_pose_and_loss_are_not_integrated():
    tracker, gray = acquire()
    reference = tracker.reference
    assert tracker.latest(1.4) is None and tracker.latest(1.58) is None
    for i, yaw in enumerate([2, 4, 6, 3, -4, -6], 30):
        t = i*.05
        value = tracker.update(image(yaw), i, t, t+.01)
        assert value.frame == i and value.pan == pytest.approx(yaw, abs=.38)
        assert value.received == t and value.off_axis < .6
    tracker.update(np.zeros_like(gray), 36, 1.8, 1.81)
    assert tracker.latest(1.81) is None and tracker.issue == "Chart unavailable"
    for i in range(37, 40):
        value = tracker.update(fresh(gray, i), i, i*.05, i*.05+.01)
        assert (value is None) == (i < 39)
    assert abs(value.pan) < .01 and tracker.reference is reference


def test_repeated_stale_late_and_off_axis_pictures_cannot_renew_a_pose():
    tracker, gray = acquire()
    frozen = fresh(gray, 29)
    for i in range(30, 40):
        assert tracker.update(frozen, i, i*.05, i*.05+.01) is None
        assert tracker.latest(i*.05+.02) is None
    assert tracker.update(gray, 40, 2, 2.2) is None
    assert tracker.update(gray, 39, 2.03, 2.04) is None
    for i in range(41, 46):
        assert tracker.update(fresh(image(pitch=4), i), i, i*.05, i*.05+.003) is None
    assert "axis" in tracker.issue
    assert tracker.update(frozen[::2], 50, 2.5, 2.5) is None


def test_full_trial_with_drifting_tag_and_chart_blank(monkeypatch):
    # A rendered reference, with fresh picture IDs. Keep this timing test
    # deterministic and exercise the actual optical detector in the tests above.
    gray = image()
    from benibridge import optics
    view = optics.detect(optics.detector(), gray)
    monkeypatch.setattr(optics, "detect", lambda _, f: view if f[20,20] else None)
    p = panel()
    trial = check.Trial(p, LENS, AXIS, clock=lambda: now+.003)
    for i in range(430):
        now = i*.05
        status(trial, now, tag=177+now*.25)
        elapsed = now - (trial.start or now)
        frame = np.zeros_like(gray) if check.HIDE+.1 <= elapsed < check.SHOW+.1 else gray
        trial.picture(fresh(frame, i), now)
        if trial.stopped():
            break
    report = trial.report()
    assert report["complete"] and not report["motion_authorized"]
    assert report["joint_reports"] == 0 and report["stats"]["stationary_check"]
    assert report["stats"]["body_tag_rate_deg_s"] == pytest.approx(.25, abs=.01)
    assert report["stats"]["holds"][1]["p95_abs_deg"] < .01
    assert report["stats"]["reacquired_ms"] < 320
    assert b"\thide\t" in p.stdin.getvalue()
    assert all(r[2] is None for r in trial.rows if check.HIDE <= r[0] < check.SHOW)
    json.dumps(report, allow_nan=False)
    for r in trial.rows:
        if 8.6 < r[0] < 9.5:
            r[9] = True
    assert not trial.report()["stats"]["stationary_check"]


def test_expiry_diagnostics_distinguish_input_delays_from_rejected_pictures():
    def sample(t, index, issue=None):
        return [t, index, 0. if issue is None else None, *([None]*7), issue]
    rows = [sample(1., 1), sample(1.06, 3, "Chart unavailable"), sample(1.12, 5),
            sample(1.23999, 6), sample(8.05, 7, "Chart blackout"), sample(9.8, 8),
            sample(10.15, 9), sample(10.35, 10)]
    times = [(i, 20.+i*.03, .003) for i in range(1, 6)] + [(9, 30., .002), (10, 30.2, .009)]
    first, second = check.interruptions(rows, times)
    assert first == dict(hold=1, after_s=1., gap_ms=120., max_sample_gap_ms=60.,
                         max_input_gap_ms=30., max_decode_ms=3., issues={"Chart unavailable": 1})
    assert second == dict(hold=2, after_s=10.15, gap_ms=200., max_sample_gap_ms=200.,
                          max_input_gap_ms=200., max_decode_ms=9., issues={})
    assert "max_input_gap_ms" not in check.interruptions(rows)[0]
    assert check.interruptions([]) == []


def test_startup_can_settle_but_an_unselected_size_change_ends_a_live_reference():
    trial = check.Trial(panel(), LENS, AXIS, clock=lambda: now+.003)
    gray = image()
    trial.picture(cv.resize(gray, (640, 480)), 0., 1)
    assert not trial.stopped() and not trial.rows and trial.tracker.reference is None
    for i in range(30):
        now = 1.+i*.05
        status(trial, now)
        trial.picture(fresh(gray, i), now, i+2)
    assert trial.rows and trial.tracker.latest(now+.01)
    with check.LiveWorker(trial) as live:
        live.dimensions((960, 720), 2.48, 32)
        live.dimensions((1280, 720), 2.49, 33)  # no corresponding sampled image
        live.dimensions((960, 720), 2.50, 34)
    result = trial.report()
    assert "1280×720" in result["failure"] and not result["stats"]["stationary_check"]
    assert [r["access_unit"] for r in result["format_changes"]] == [1, 2, 33]
    assert trial.tracker.latest(now+.02) is None
    assert live.size_counts == {"960×720": 2, "1280×720": 1}


def test_uncalibrated_size_only_reports_chart_diagnostics_and_cannot_pass():
    trial = check.Trial(panel(), LENS, AXIS, clock=lambda: now+.003)
    gray = cv.resize(image(), (1280, 960))
    for now in [0., 1., 7.99, 8.]:
        assert not trial.stopped()
        status(trial, now)
        trial.picture(gray, now)
    result = trial.report()
    assert "1280×960" in trial.failure and not result["stats"]["stationary_check"]
    assert not trial.rows and not trial.start and trial.tracker.reference is None
    assert result["setup_reasons"]["Waiting for calibrated format"] == 4
    assert result["format_changes"][0]["max_corners"] >= 16
    assert all(h["max_gap_ms"] is None for h in result["stats"]["holds"])
    json.dumps(result, allow_nan=False)


def test_changed_posture_wins_over_a_small_velocity_and_cannot_restart():
    trial = check.Trial(panel(), LENS, AXIS)
    status(trial, 1.)
    msg = trial.feedback.types[ROBOT]()
    msg.data.robot_state, msg.data.velocity, msg.data.abnormal_flags = 3, -1, 0
    trial.observe(ROBOT, msg.SerializeToString(), 1.1)
    assert trial.stopped() and "robot_state=3" in trial.failure
    assert trial.rows == [] and not trial.report()["stats"]["stationary_check"]


def test_stale_and_partial_status_never_qualify():
    trial = check.Trial(panel(), LENS, AXIS)
    status(trial, 1.)
    assert trial.ready(1.1) and not trial.ready(1.3)
    status(trial, 1.4, velocity=1)
    assert not trial.ready(1.42)
    status(trial, 1.5)
    assert not trial.ready(1.51) and trial.ready(1.6)
    msg = trial.feedback.types[ROBOT]()
    msg.data.robot_state = 0
    trial.observe(ROBOT, msg.SerializeToString(), 1.62)
    assert not trial.ready(1.63)
    status(trial, 1.7, velocity=-1)
    assert trial.stopped() and not trial.report()["stats"]["stationary_check"]


def scene(seed):
    gray = np.full((720, 960), 180, np.uint8)
    rng = np.random.default_rng(seed)
    for x, y, r, c in rng.integers([0, 0, 3, 10], [960, 720, 19, 245], size=(1300, 4)):
        cv.circle(gray, (int(x), int(y)), int(r), int(c), -1, cv.LINE_AA)
    return gray


def test_scene_pan_matches_rendered_camera_and_does_not_rebase_on_occlusion():
    axis = np.array([-.00274629, .96938237, -.24554077])
    model = ScenePan(LENS, axis, [0., 0., -1.])
    src = scene(134)
    assert not model.seed(np.zeros_like(src))
    assert model.seed(src)
    with pytest.raises(ValueError):
        model.seed(scene(3))
    for deg in [1, 6, -6, -15, 15, 0]:
        rotation = cv.Rodrigues(axis*np.radians(deg))[0]
        transform = LENS.k @ rotation.T @ np.linalg.inv(LENS.k)
        gray = cv.warpPerspective(src, transform, (960, 720))
        estimate = model.update(gray)
        assert estimate.pan_deg == pytest.approx(deg, abs=.08)
        assert estimate.inliers >= 24 and estimate.sectors >= 5
    assert model.update(np.zeros_like(src)) is None
    assert model.update(scene(18)) is None
    assert model.update(np.roll(src, 20, axis=0)) is None
    assert model.update(src).pan_deg == pytest.approx(0., abs=.01)


def test_scene_pan_rejects_local_or_conflicting_motion():
    model = ScenePan(LENS, AXIS, [0., 0., -1.])
    rng = np.random.default_rng(33)
    local = rng.uniform([300., 240.], [470., 350.], size=(200, 2))
    assert model.estimate(local, local) is None
    points = rng.uniform([180., 135.], [780., 550.], size=(200, 2))
    moved = points.copy()
    moved[:90] += [0, 30]
    assert model.estimate(points, moved) is None
    moved[:80] = points[:80]
    assert model.estimate(points, moved).inliers == 190
    # Discarded optical-flow tracks must not make a minority look unanimous.
    assert model.estimate(points[:100], points[:100], matched=200) is None


def test_scene_resolves_subpixel_pan_without_accumulating_or_moving_the_reference():
    axis = np.array([-.00274629, .96938237, -.24554077])
    model = ScenePan(LENS, axis, [0., 0., -1.])
    original = scene(134)
    seed = original.copy()
    assert model.seed(seed)
    seed.fill(0)  # The source is allowed to reuse its buffer.
    for deg in [.025, .05, -.025, -.05, 0.]:
        turn = cv.Rodrigues(axis*np.radians(deg))[0]
        warp = LENS.k @ turn.T @ np.linalg.inv(LENS.k)
        picture = cv.warpPerspective(original, warp, (960, 720))
        estimate = model.update(picture)
        assert estimate.pan_deg == pytest.approx(deg, abs=.006)
        assert estimate.pivot_pan_deg == pytest.approx(deg, abs=.02)
        assert estimate.inliers >= .72 * estimate.matches


def test_geometry_veto_rejects_coherent_near_scene_parallax():
    from benibridge.hinge import pivot_for_right
    axis = np.float64(AXIS)
    turn = cv.Rodrigues(axis*np.radians(15.))[0]
    actual = np.array([0., 0., -2.])
    start = dict(rotation=np.eye(3), camera_xyz=np.zeros(3))
    right = dict(rotation=turn.T, camera_xyz=(np.eye(3)-turn) @ actual)
    pivot = pivot_for_right(axis, start, right)
    assert np.allclose(pivot, actual)
    with pytest.raises(ValueError):
        pivot_for_right(axis, start, dict(right, camera_xyz=np.zeros(3)))
    with pytest.raises(ValueError):
        ScenePan(LENS, axis, axis)
    model = ScenePan(LENS, axis, pivot)
    pixels = np.float64(np.mgrid[170:660:12, 145:560:12].reshape(2, -1).T)
    rot = cv.Rodrigues(axis*np.radians(-10.))[0]
    for depth in (8., 120.):
        xyz = (model.bearings(pixels)*depth - (np.eye(3)-rot) @ actual) @ rot
        after = cv.projectPoints(xyz, np.zeros(3), np.zeros(3), LENS.k, LENS.d)[0].reshape(-1, 2)
        result = model.estimate(pixels, after)
        if depth < 10:
            assert result is None and "Parallax" in model.issue
        else:
            assert result.pivot_pan_deg == pytest.approx(-10., abs=.01)
            assert result.pan_deg == pytest.approx(-10., abs=.25)


def test_scene_trial_never_uses_body_angle_when_feature_matches_are_lost(monkeypatch):
    from benibridge.scene_pan import SceneEstimate
    trial = check.Trial(panel(), LENS, AXIS, clock=lambda: now+.008, scene=True, pivot=[0., 0., -1.])
    gray = scene(82)
    estimate = SceneEstimate(.01, 60, 58, 6, .1, .02)
    monkeypatch.setattr(trial.tracker.model, "update", lambda _: estimate)
    for i in range(430):
        now = i*.05
        status(trial, now, tag=45+now*.25)
        trial.picture(fresh(gray, i), now)
        if trial.stopped():
            break
    result = trial.report()
    assert result["stats"]["stationary_check"] and result["loss_test"] == "withheld pictures"
    assert result["stats"]["holds"][1]["median_deg"] == .01
    assert all(row[2] is None for row in trial.rows if check.HIDE+.1 < row[0] < check.SHOW)
    assert trial.rows[0][3:8] == [None]*5 and trial.rows[0][11:] == [60, 58, 6, .1, .02]
    assert not result["motion_authorized"]


def test_status_gaps_preserve_only_diagnostic_geometry_and_still_fail_the_hold(monkeypatch):
    from benibridge.scene_pan import SceneEstimate
    trial = check.Trial(panel(), LENS, AXIS, clock=lambda: now+.008, scene=True, pivot=[0., 0., -1.])
    gray = scene(9)
    estimate = SceneEstimate(.01, 60, 58, 6, .1, .02)
    monkeypatch.setattr(trial.tracker.model, "update", lambda _: estimate)
    for i in range(430):
        now = i*.05
        status(trial, now, velocity=-1 if i == 62 else 0)
        trial.picture(fresh(gray, i), now)
        if i == 62:
            assert trial.tracker.latest(now+.01) is None
            assert trial.tracker.consecutive == 0
            assert b"Waiting for stationary status" in trial.panel.stdin.getvalue().splitlines()[-1]
        if trial.stopped():
            break
    result = trial.report()
    assert result["complete"] and not result["motion_authorized"]
    assert result["speed_s_cm_s"] == [[round(3.1-trial.start, 5), -1]]
    blocked = [r for r in trial.scene_diagnostics if r[3]]
    assert blocked[0][3] == "Check velocity" and blocked[1][3] == "Waiting after speed report"
    assert all(r[2] == .01 for r in blocked)
    assert not any(check.HIDE <= r[0] < check.SHOW for r in trial.scene_diagnostics)
    official = {r[1]:r for r in trial.rows}
    for r in blocked:
        assert official[r[1]][2] is None and not official[r[1]][9]
    last = blocked[-1][1]
    assert [official[last+i][2] for i in (1, 2, 3)] == [None, None, .01]
    stats = result["stats"]
    assert stats["dropout_confirmed"] and not stats["stationary_check"]
    assert "exceeds 250 ms" in check.conclusion(stats, None)
    assert check.conclusion(stats, "Stopped").startswith("STOP")
    json.dumps(result, allow_nan=False)


def test_stationary_outcome_wording_matches_the_result():
    stats = dict(stationary_check=True, interruptions=[])
    assert check.conclusion(stats, None) == "PASS · Stationary check"
    stats["interruptions"] = [dict(gap_ms=180)]
    assert check.conclusion(stats, None) == "PASS · Static with gaps"
    assert check.conclusion(stats, "Session ended").startswith("STOP")


def test_scene_image_diagnostics_include_processing_time_without_filling_accepted_gaps():
    def row(t, index, angle):
        return [t, index, angle, *([None]*5), 15.]
    rows = [row(0., 1, .01), row(.11, 4, None), row(.14, 5, None),
            row(.21, 8, .02), row(8.1, 100, None), row(10.2, 133, None)]
    diagnostics = [[.11, 4, .02, "Check velocity", None],
                   [.14, 5, None, "Check velocity", "Repeated picture"],
                   [.21, 8, .02, None, None], [10.2, 133, None, None, "No scene detail"]]
    first, second = check.scene_summary(rows, diagnostics)
    assert first["pictures"] == 4 and first["matches"] == 3
    assert first["status_blocks"] == 2 and first["matches_while_blocked"] == 1
    assert first["max_receipt_gap_ms"] == 110 and first["max_age_at_replacement_ms"] == 125
    assert first["expired_before_replacement"] == 1 and first["total_over_expiry_ms"] == 5
    assert second["matches"] == 0 and "max_receipt_gap_ms" not in second
    assert rows[1][2] is None and check.scene_summary(rows, []) is None


def test_strict_hevc_picture_ids_match_the_source_units(clip):
    from benibridge import h265
    from types import SimpleNamespace
    seen = []
    trial = SimpleNamespace(stopped=lambda: False, failure=None,
                            picture=lambda gray, t: seen.append((sink.input_index, gray.shape)))
    with check.decoder() as worker, check.CameraSink(trial, worker, interval=0, strict_frames=True) as sink:
        for au, _ in h265.access_units(h265.split_nals(clip.read_bytes())):
            sink.write(len(au).to_bytes(4, "big")+au)
            sink.flush()
        assert not trial.failure, trial.failure
        assert len(seen) == sink.input_index == sink.decoded > 0
        assert seen == [(i+1, (480, 640)) for i in range(sink.input_index)]


@pytest.mark.parametrize("videotoolbox", [False, pytest.param(True, marks=pytest.mark.skipif(
    sys.platform != "darwin", reason="Apple decoder"))])
def test_optional_decoders_preserve_every_gray_picture_and_restart_id(clip, videotoolbox):
    from hashlib import sha256
    from types import SimpleNamespace
    from benibridge import h265
    units = list(h265.access_units(h265.split_nals(clip.read_bytes())))

    def read(enabled):
        frames = []
        trial = SimpleNamespace(stopped=lambda: False, failure=None,
                                picture=lambda gray, t: frames.append(sha256(gray).digest()))
        backend = check.decoder(slices=enabled and not videotoolbox, videotoolbox=enabled and videotoolbox)
        with backend as worker, check.CameraSink(
                trial, worker, interval=0, strict_frames=True) as sink:
            for au, _ in units:
                sink.write(len(au).to_bytes(4, "big")+au)
                sink.flush()
            assert not trial.failure and len(frames) == len(units) > 1
            assert sink.restart_units == [i for i, (_, key) in enumerate(units, 1) if key]
        return frames

    assert read(False) == read(True)


def test_software_slices_and_videotoolbox_are_exclusive():
    with pytest.raises(ValueError, match="Choose one"):
        with check.decoder(slices=True, videotoolbox=True):
            pytest.fail("Decoder must not start with conflicting settings")


def test_all_decoded_sizes_are_reported_even_when_the_tracker_skips_frames(clip):
    from benibridge import h265
    trial = check.Trial(panel(), LENS, AXIS)
    with check.decoder() as worker, check.LiveWorker(trial) as live, check.CameraSink(
            live, worker, interval=60, strict_frames=True, on_dimensions=live.dimensions) as sink:
        live.picture_id = lambda: sink.input_index
        for au, _ in h265.access_units(h265.split_nals(clip.read_bytes())):
            sink.write(len(au).to_bytes(4, "big")+au)
            sink.flush()
    assert not trial.failure and trial.frame == 1 and not trial.rows
    assert live.size_counts == {"640×480": sink.decoded} and sink.decoded > 1
    assert trial.size_checks[0]["size"] == [640, 480]


def test_receiver_never_queues_a_second_picture_or_changes_its_identity():
    from threading import Event
    from types import SimpleNamespace
    events = []
    processing, finish = Event(), Event()
    def picture(gray, stamp, index):
        processing.set()
        assert finish.wait(2)
        events.append((stamp, index))
    sample = SimpleNamespace(failure=None, stopped=lambda: False, picture=picture,
                             observe=lambda topic, payload, stamp: events.append((topic, stamp)))
    with check.LiveWorker(sample) as live:
        live.picture_id = lambda: 12
        live.picture(None, 1.)
        assert processing.wait(2)
        live.picture_id = lambda: 13
        live.picture(None, 1.05)
        live.observe(ROBOT, b"payload", 1.06)
        live.observe("ignore", b"unrelated", 1.07)
        finish.set()
    assert not live.thread.is_alive() and not sample.failure
    assert events == [(1., 12), (ROBOT, 1.06)] and live.skipped == 1


def test_status_backlog_and_worker_errors_end_the_trial():
    from types import SimpleNamespace
    trial = SimpleNamespace(failure=None, stopped=lambda: False)
    loop = check.LiveWorker(trial)
    for i in range(65):
        loop.observe(ROBOT, b"x", i)
    assert loop.stopped() and loop.failure == "Status backlog"
    with check.LiveWorker(trial) as worker:
        worker.observe(ROBOT, b"x", 1)
    assert worker.stopped() and "Pose processing failed" in trial.failure
