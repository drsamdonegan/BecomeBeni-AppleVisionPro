import io
import importlib.util
import json
from types import SimpleNamespace

import pytest

cv = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")
if importlib.util.find_spec("av") is None:
    pytest.skip("The separate HEVC decoder needs PyAV", allow_module_level=True)

from benibridge import check_optics as check, h265, optics
from benibridge.feedback import MODE, ROBOT

SIZE = (960, 720)
K = np.float64([[436, 0, 484], [0, 437, 359], [0, 0, 1]])
BOARD = optics.BOARD.generateImage((1200, 750))


def chart(i, flat=False):
    # Known camera, rigid planar chart, centred square-pixel display.
    tilt = np.array([[-.27, .21, .08, .4][i % 4], [.36, -.32, .25, -.35, .17][i % 5], .04])
    rotation = cv.Rodrigues(np.zeros(3) if flat or not i else tilt)[0]
    centre = np.array([0, 0, 12.]) if not i else np.array([i % 5 - 2., (i % 3 - 1.) * 1.6, 9.+i%6])
    H = K @ np.column_stack((rotation[:, :2], centre - rotation @ [4., 2.5, 0.]))
    src = np.array([[1/150, 0, .5/150], [0, 1/150, .5/150], [0, 0, 1]])
    return cv.GaussianBlur(cv.warpPerspective(BOARD, H @ src, SIZE, borderValue=245), (3, 3), .6)


def panel():
    return SimpleNamespace(stdin=io.BytesIO(), poll=lambda: None)


def status(trial, stamp, body=0, locked=1):
    for topic, fields in [(ROBOT, dict(robot_state=body, velocity=0, abnormal_flags=0,
                                      gimbal_angle=703, pitch_angle=-11)),
                          (MODE, dict(is_locked=locked, current_mode=1, sub_mode=0,
                                      sub_mode_state=bytes(14)))]:
        msg = trial.feedback.types[topic]()
        for key, value in fields.items():
            setattr(msg.data, key, value)
        trial.observe(topic, msg.SerializeToString(), stamp)


def test_physical_lens_fit_on_synthetic_board_and_status():
    trial = check.Trial(panel())
    stamp = 100.
    for i in range(16):
        gray = chart(i)
        for step in range(54 if i == 0 else 5):
            status(trial, stamp)
            trial.picture(gray, stamp+.02)
            stamp += .1
    assert trial.completed_fixed and trial.stopped() and not trial.failure
    result = check.result_for(trial, 150, 130)
    json.dumps(result, allow_nan=False)
    fit = result["optics"]
    assert fit["accepted"], fit
    np.testing.assert_allclose(np.array(fit["camera_matrix"])[:2, :], K[:2, :], atol=8)
    assert fit["max_holdout_px"] < 1 and fit["held_out"] == 4
    fixed = result["stationary"]
    assert fixed["status_angle_deg"] == [70.3, 70.3]
    assert fixed["target_span_deg"] == [0, 0] and max(np.abs(fixed["target_bearing_deg"])) < 1
    assert not result["motion_authorized"]
    assert not check.result_for(trial, 10, 10, "Stopped")["optics"]["accepted"]


def test_front_parallel_degenerate_views_and_missing_positions_do_not_calibrate():
    d = optics.detector()
    views = [optics.detect(d, chart(i, True)) for i in range(16)]
    assert not optics.calibrate(views, SIZE)["accepted"]
    assert not optics.calibrate(views[:10], SIZE)["accepted"]
    assert optics.detect(d, np.full((720, 960), 100, np.uint8)) is None


def test_final_banner_uses_fit_result_even_when_all_views_are_collected(capsys):
    p = panel()
    waits = []
    p.wait = lambda timeout: waits.append(timeout)
    check.show_result(p, dict(views=16, optics=dict(accepted=False, reason="Unstable fit.")))
    assert b"16\tLens calibration incomplete\tUnstable fit." in p.stdin.getvalue()
    assert "incomplete" in capsys.readouterr().out
    check.show_result(p, dict(views=14, optics=dict(accepted=True, max_holdout_px=.182)))
    assert b"14\tLens calibration passed\t14 views." in p.stdin.getvalue()
    assert "0.182 px" in capsys.readouterr().out
    assert waits == [6, 6]
    p.poll = lambda: 0
    check.show_result(p, dict(views=2, optics=dict(accepted=False, reason="Stopped by operator.")))
    assert "Stopped by operator." in capsys.readouterr().out and waits == [6, 6]


def test_corrupted_holdout_cannot_publish_a_lens():
    reader = optics.detector()
    views = [optics.detect(reader, chart(i)) for i in range(16)]
    views[3].xy[0] += 40
    result = optics.calibrate(views, SIZE)
    assert not result["accepted"] and "camera_matrix" not in result


def test_missing_target_or_changed_resolution_does_not_create_a_profile():
    t = check.Trial(panel())
    status(t, 20)
    t.picture(np.full((720, 960), 120, np.uint8), 20.01)
    t.picture(np.full((360, 480), 120, np.uint8), 20.12)
    assert t.stopped()
    r = check.result_for(t, 2, 2, t.failure)
    assert not r["optics"]["accepted"] and "resolution changed" in r["optics"]["reason"]
    assert not r["motion_authorized"] and not r["stationary"]["usable"]


def test_motion_or_unlock_ends_collection_and_missing_status_cannot_count():
    for state, locked in [(1, 1), (0, 0), (3, 0)]:
        t = check.Trial(panel())
        status(t, 50., state, locked)
        assert t.stopped() and t.failure
    t = check.Trial(panel())
    status(t, 40.)
    t.picture(chart(0), 50.)
    assert not t.fixed and not t.collector.views


def test_stationary_check_needs_fresh_samples_and_handles_wrap():
    rows = [(i*.1, 480, 360, 179 if i%2 else -179, -1, .01) for i in range(40)]
    assert optics.fixed_summary(rows, {})["status_span_deg"] == 2.
    assert not optics.fixed_summary(rows[:6], {})["usable"]
    rows[-1] = (*rows[-1][:-1], .3)
    assert not optics.fixed_summary(rows, {})["usable"]


def test_held_duplicate_and_partial_motion_never_count_again():
    c = optics.Collector(SIZE)
    reader = optics.detector()
    a, b = (optics.detect(reader, chart(i)) for i in (0, 1))
    for i in range(10):
        c.offer(a, i/10)
    for i in range(10, 20):
        c.offer(a if i%2 else b, i/10)
    assert len(c.views) == 1
    c.offer(None, 2.)
    assert c.offer(b, 2.1) == "moving"


def test_actual_hevc_pipe_uses_only_numeric_observations(clip):
    t = check.Trial(panel())
    with check.decoder() as worker, check.CameraSink(t, worker) as sink:
        for au, _ in h265.access_units(h265.split_nals(clip.read_bytes())):
            sink.write(len(au).to_bytes(4, "big"))
            sink.write(au)
            sink.flush()
        assert not t.failure, t.failure
        assert sink.decoded > 0 and t.collector and not t.collector.views
        assert sink.getvalue() == b""
    assert worker.poll() == 0
