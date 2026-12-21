import importlib.util
import io
import json
from types import SimpleNamespace

import pytest

cv = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")
if importlib.util.find_spec("av") is None:
    pytest.skip("The separate HEVC decoder needs PyAV", allow_module_level=True)

from benibridge import gimbal, optics, check_gimbal as check
from benibridge.feedback import MODE, ROBOT

K = np.float64([[481, 0, 481], [0, 481, 370], [0, 0, 1]])
REPORT = dict(optics=dict(accepted=True, size=[960, 720], camera_matrix=K, distortion=[0]*5),
              chart_points=[dict(xy=[[130, 110], [830, 110], [830, 610], [130, 610]])])
LENS = gimbal.Lens(REPORT)
TARGET = optics.BOARD.generateImage((1600, 1000))


def image(yaw=0, pitch=0, dx=0, scale=4, dy=0):
    # A fixed tilted plane. Rotate the camera at the same point, or translate
    # it to verify that image shifts alone cannot satisfy the rotation test.
    board = cv.Rodrigues(np.float64([.22, -.14, .02]))[0]
    turning = cv.Rodrigues(np.radians([0., yaw, 0.]))[0] @ cv.Rodrigues(np.radians([pitch, 0., 0.]))[0]
    offset = np.float64([-dx, .4-dy, 10]) - board @ [4., 2.5, 0.]
    h = K @ turning.T @ np.column_stack((board[:, :2], offset))
    pixels = np.array([[1/200, 0, .5/200], [0, 1/200, .5/200], [0, 0, 1]])
    # Integrate over pixel areas. Point sampling a 1600 px chart into 300 px
    # aliases the square edges and biases the recovered plane normal.
    sub = np.array([[scale, 0, (scale-1)/2], [0, scale, (scale-1)/2], [0, 0, 1.]])
    out = cv.warpPerspective(TARGET, sub @ h @ pixels, (960*scale, 720*scale), borderValue=240)
    return cv.GaussianBlur(cv.resize(out, (960, 720), interpolation=cv.INTER_AREA), (3, 3), .6)


def panel():
    return SimpleNamespace(stdin=io.BytesIO(), poll=lambda: None)


def status(hold, t, tag=179, locked=1, steering=0, velocity=0):
    for topic, values in [(ROBOT, dict(robot_state=0, velocity=velocity, abnormal_flags=0,
                                       gimbal_angle=round(tag*10), pitch_angle=-10, roll_angle=0)),
                          (MODE, dict(current_mode=1, sub_mode=0, is_locked=locked, is_paused=0,
                                      ego_active=0, sub_mode_state=bytes([steering])+bytes(13)))]:
        msg = hold.feedback.types[topic]()
        for key, value in values.items():
            setattr(msg.data, key, value)
        hold.observe(topic, msg.SerializeToString(), t)


def snapshot(yaw=0, tag=179, pitch=0, dx=0, dy=0):
    hold = check.Hold(panel(), LENS, "test")
    gray = image(yaw, pitch, dx, dy=dy)
    for i in range(32):
        status(hold, 40+i/10, tag)
        hold.picture(gray, 40.03+i/10)
        if hold.stopped():
            break
    assert hold.done and not hold.failure
    return hold.finish(150, 150)


def test_directions_and_translation_with_real_detector():
    start = snapshot()
    for yaw, pitch in [(5, 0), (-5, 0), (0, -4), (0, 4), (6, -3)]:
        d = gimbal.difference(start, snapshot(yaw, pitch=pitch))
        assert d["yaw_deg"] == pytest.approx(yaw, abs=.38)
        assert d["pitch_deg"] == pytest.approx(pitch, abs=.38)
    shifted = gimbal.difference(start, snapshot(dx=.8))
    assert abs(shifted["yaw_deg"]) < .4 and abs(shifted["target_shift_deg"][0]) > 3
    with pytest.raises(check.Stop):
        check.verify_step("right", shifted)


def test_sequence_with_angle_wrap_checks_both_signs_and_return(monkeypatch):
    start, right, left = snapshot(), snapshot(5, -176), snapshot(-5, 174)
    poses = iter([start, start, right, left, start])
    monkeypatch.setattr(check, "measure", lambda *args: next(poses))
    monkeypatch.setattr(check.time, "sleep", lambda *args: None)
    turns = []
    monkeypatch.setattr(check, "pilot_turn", lambda _, title, token: turns.append(token))
    report = {"holds": {}, "changes": {}, "motion_authorized": False}
    assert "same sign" in check.sequence(panel(), LENS, report, False)
    assert turns == [2, 3, 4] and not report["motion_authorized"]
    assert report["changes"]["right"]["tag_delta_deg"] == 5
    json.dumps(report, allow_nan=False)
    right["tag_deg"], left["tag_deg"] = 174, -176
    assert "opposite" in check.comparison(report["holds"])
    right["tag_deg"] = 179
    assert "disagrees" in check.comparison(report["holds"])
    left["tag_span_deg"] = 5
    assert "varied" in check.comparison(report["holds"])


def test_aliased_board_still_recovers_pan_sign():
    reader = optics.detector()
    def pose(yaw):
        return LENS.locate(optics.detect(reader, image(yaw, scale=1)))
    for yaw in [5, -5]:
        pan, tilt, _ = gimbal.relative(pose(0), pose(yaw))
        assert abs(pan-yaw) < .4 and abs(tilt) < 1.0


def test_stationary_nonretained_and_moving_base_do_not_pass():
    start = snapshot()
    delta = gimbal.difference(start, start)
    with pytest.raises(check.Stop, match="No retained"):
        check.verify_step("right", delta)
    with pytest.raises(check.Stop, match="Base"):
        check.verify_step("right", dict(delta, body_pitch_delta_deg=3))
    with pytest.raises(check.Stop, match="repeat"):
        check.verify_step("repeat", dict(delta, yaw_deg=3))
    with pytest.raises(check.Stop):
        check.verify_step("left", dict(delta, yaw_deg=4))
    with pytest.raises(check.Stop):
        check.comparison({"start": start})


def test_fresh_stationary_reports_are_mandatory():
    for change in [dict(locked=0), dict(steering=1), dict(velocity=1)]:
        hold = check.Hold(panel(), LENS, "first")
        status(hold, 50, **change)
        assert hold.stopped() and hold.failure
    hold = check.Hold(panel(), LENS, "first")
    gray = image()
    status(hold, 50)
    for i in range(40):
        hold.picture(gray, 50+i*.1)
    assert not hold.done and not hold.samples
    hold.picture(gray[::2], 55)
    assert hold.failure
    with pytest.raises(check.Stop):
        hold.finish(30, 30)


def test_unknown_geometry_and_invalid_points_rejected():
    with pytest.raises(ValueError):
        gimbal.Lens(dict(REPORT, optics=dict(REPORT["optics"], accepted=False)))
    assert LENS.locate(None) is None
    v = optics.detect(optics.detector(), image())
    v.xy[2] += 24
    assert LENS.locate(v) is None
    v.xy[:] = 0
    assert LENS.locate(v) is None


def test_partial_packet_breaks_a_hold_and_never_hides_explicit_motion():
    hold = check.Hold(panel(), LENS, "right")
    frame = image()
    status(hold, 40)
    hold.picture(frame, 40.01)
    assert len(hold.samples) == 1
    msg = hold.feedback.types[ROBOT]()
    msg.data.gimbal_angle = 10
    hold.observe(ROBOT, msg.SerializeToString(), 40.1)
    hold.picture(frame, 40.11)
    assert not hold.samples and not hold.done and ROBOT not in hold.ready
    assert hold.diagnostics()["partial"] == 1 and "velocity" in hold.diagnostics()["missing"]
    status(hold, 40.2)
    hold.picture(frame, 40.21)
    assert len(hold.samples) == 1
    msg.data.velocity = 2
    hold.observe(ROBOT, msg.SerializeToString(), 40.3)
    status(hold, 40.4)
    assert hold.stopped() and "velocity=2" in hold.failure
    assert hold.diagnostics()["body"]["velocity"] == 2
    assert hold.diagnostics()["step"] == "right"


def test_drift_fit_uses_only_stationary_samples_with_wrap_and_known_gap():
    def collect(yaw, start, rate=.23):
        hold = check.Hold(panel(), LENS, "drift", origin=100.)
        gray = image(yaw)
        for i in range(111):
            t = start + i/10
            status(hold, t+100, gimbal.wrap(179 + rate*t - yaw))
            hold.picture(gray, t+100.03)
            if hold.stopped():
                break
        return hold.finish(600, 600)
    a = collect(5, 0)
    b = collect(0, 40)
    stats = gimbal.drift_comparison(a, b)
    assert stats["fits_consistent"] and stats["opposite_sign_error_deg"] < .4
    assert stats["predicted_drift_deg"] == pytest.approx(9.2, abs=.12)
    assert stats["adjusted_deg"] == pytest.approx(5, abs=.1)
    assert not gimbal.drift_comparison(a, collect(0, 40, rate=.05))["fits_consistent"]
    with pytest.raises(ValueError):
        gimbal.drift_comparison(b, a)


def test_drift_rejects_noncontiguous_or_rotating_targets():
    p = LENS.locate(optics.detect(optics.detector(), image()))
    moved = LENS.locate(optics.detect(optics.detector(), image(3)))
    samples = [gimbal.Sample(i/10, p, i/50, 0, 0, .02) for i in range(101)]
    with pytest.raises(ValueError):
        gimbal.drift(samples[:30] + samples[40:], 0)
    samples[-1].pose = moved
    with pytest.raises(ValueError):
        gimbal.drift(samples, 0)


def test_independent_axis_and_live_left_trial(monkeypatch):
    from benibridge import hinge
    start = snapshot()
    axis = hinge.axis_for_right(start, snapshot(10))
    with pytest.raises(ValueError):
        hinge.axis_for_right(start, snapshot(-10))
    with pytest.raises(ValueError):
        hinge.project(axis, np.eye(3), np.zeros((3, 3)))
    observations = []
    for yaw, t in [(0, 5), (-8, 45), (1, 85)]:
        row = snapshot(yaw)
        row["drift"] = dict(tag_deg=.2*t-yaw, rate_deg_s=.2, rms_deg=.04,
                            max_error_deg=.08, time_s=t)
        observations.append(row)
    steps = iter(observations)
    monkeypatch.setattr(check, "measure", lambda *args, **kwargs: next(steps))
    turns = []
    monkeypatch.setattr(check, "pilot_turn", lambda _, title, token: turns.append(token))
    report = dict(holds={}, changes={})
    check.left_trial(panel(), LENS, report, axis)
    assert turns == [1, 2]
    for name, expected in [("left", -8), ("centre", 9)]:
        arc = report["arcs"][name]
        assert arc["pan_deg"] == pytest.approx(expected, abs=.35)
        assert arc["residual_deg"] < .5 and arc["opposite_sign_error_deg"] < .35
        assert arc["single_axis_consistent"] and not arc["motion_authorized"]
    json.dumps(report, allow_nan=False)
    wrong = snapshot(-8, pitch=5)
    wrong["drift"] = observations[1]["drift"]
    assert not hinge.evaluate(axis, observations[0], wrong)["single_axis_consistent"]


def interrupted():
    h = check.Hold(panel(), LENS, "starting view", 0., initial_baseline=True)
    frame = image()
    for i in range(50):
        status(h, i/10)
        h.picture(frame, i/10+.025)
    status(h, 5., velocity=1)
    h.picture(frame, 5.025)
    assert not h.done and not h.stopped() and not h.samples and not h.history
    return h, frame


def test_speed_spike_before_first_turn_discards_all_prior_observations():
    h, frame = interrupted()
    for i in range(51, 160):
        status(h, i/10)
        h.picture(frame, i/10+.025)
        if h.done:
            break
    row = h.finish(800, 800)
    assert 35 <= h.diagnostics()["baseline_restart"]["discarded"] < 50
    assert row["drift"]["matches"][0][0] >= 5.1
    assert row["drift"]["span_s"] >= 10
    assert row["drift"]["time_s"] >= 10


def test_no_retry_for_sustained_speed_second_event_shift_or_post_turn():
    h, frame = interrupted()
    status(h, 5.1, velocity=1)
    assert h.failure
    h, frame = interrupted()
    status(h, 5.1)
    h.picture(frame, 5.125)
    status(h, 5.2, velocity=1)
    assert h.failure
    h, frame = interrupted()
    status(h, 5.1)
    h.picture(image(dx=.2), 5.125)
    assert h.failure and "shifted" in h.failure
    for speed, before in [(1, False), (-1, False), (2, True)]:
        h = check.Hold(panel(), LENS, "test", 0., initial_baseline=before)
        status(h, 1)
        h.picture(frame, 1.01)
        status(h, 1.1, velocity=speed)
        assert h.failure and h.restart is None


def test_optical_tilt_is_independent_of_telemetry_yaw_and_handoffs_are_exclusive(monkeypatch):
    rows = iter([snapshot(tag=170), snapshot(pitch=4, tag=-167),
                 snapshot(pitch=-4, tag=-150), snapshot(tag=-135)])
    order = []
    def read(_, lens, name, log, *args, **kwargs):
        order.append(name)
        assert kwargs.get("initial_baseline", False) == (name == "starting view")
        if name != "starting view":
            assert kwargs["reference"][0] == check.hinge.IMAGE_RIGHT
        return next(rows)
    monkeypatch.setattr(check, "measure", read)
    monkeypatch.setattr(check, "pilot_turn", lambda _, title, token: order.append(token))
    report = dict(holds={}, changes={}, motion_authorized=False)
    check.tilt_trial(panel(), LENS, report)
    assert order == ["starting view", 1, "up", 2, "down", 3, "centre"]
    for name, expected in [("up", 4), ("down", -4), ("centre", 0)]:
        step = report["tilt"][name]
        assert step["accepted"] and not step["motion_authorized"]
        assert step["tilt_deg"] == pytest.approx(expected, abs=.4)
    json.dumps(report, allow_nan=False)


def test_tilt_stops_on_unretained_or_contaminated_view():
    start = snapshot()
    up = snapshot(pitch=5)
    for step, observation in [
        ("up", start), ("up", snapshot(dy=.7)), ("up", snapshot(yaw=6, pitch=4)),
        ("up", dict(up, pitch_deg=start["pitch_deg"]+5)),
        ("up", dict(up, roll_deg=start["roll_deg"]+1)),
        ("down", up), ("up", dict(up, ray=start["ray"])), ("centre", up),
    ]:
        result = check.hinge.tilt_observation(start, observation, step)
        assert not result["accepted"] and result["reason"]
        assert not result["motion_authorized"]


def test_no_downward_prompt_after_failed_up_and_no_session_after_cancel(monkeypatch):
    same = snapshot()
    calls = []
    def read(*args, **kwargs):
        calls.append("sample")
        return same
    monkeypatch.setattr(check, "measure", read)
    monkeypatch.setattr(check, "pilot_turn", lambda _, title, token: calls.append(token))
    saved = dict(holds={}, changes={})
    with pytest.raises(check.Stop, match="No clear tilt"):
        check.tilt_trial(panel(), LENS, saved)
    assert calls == ["sample", 1, "sample"]
    assert saved["tilt"]["up"]["accepted"] is False
    calls.clear()
    closed = panel()
    closed.poll = lambda: 0
    with pytest.raises(check.Stop, match="operator"):
        check.tilt_trial(closed, LENS, dict(holds={}, changes={}))
    assert calls == ["sample", 1]


def test_live_vertical_readout_tracks_the_image_not_the_pan_axis():
    initial = snapshot()
    p = panel()
    h = check.Hold(p, LENS, "up", reference=(check.hinge.IMAGE_RIGHT, initial["rotation"]))
    status(h, 10.)
    h.picture(image(pitch=4), 10.01)
    message = p.stdin.getvalue().decode()
    assert "Optical tilt" in message and "° up" in message and "Optical pan" not in message


def test_initial_speed_before_first_picture_needs_all_new_samples():
    h = check.Hold(panel(), LENS, "starting view", 0., initial_baseline=True)
    gray = image()
    for i in range(15):
        status(h, i*.1, velocity=int(i in (0, 5)))
        h.picture(gray, i*.1+.02)
    assert not h.stopped() and not h.startup_complete
    assert h.seen == 0 and not h.samples and not h.history
    for i in range(15, 150):
        status(h, i*.1)
        h.picture(gray, i*.1+.02)
        if h.stopped():
            break
    result = h.finish(805, 805)
    assert result["drift"]["matches"][0][0] >= 1.6
    assert h.diagnostics()["startup_recovered"] and h.restart is None
    assert h.diagnostics()["speed_time_s_cm_s"][0] == [0, 1]


def test_no_start_if_velocity_persists_or_status_is_sparse():
    for i in (1, -1):
        h = check.Hold(panel(), LENS, "start", 0., initial_baseline=True)
        for t in range(85):
            status(h, t/10, velocity=i)
        assert h.stopped() and "No stable zero" in h.failure and not h.samples
    h = check.Hold(panel(), LENS, "start", 0., initial_baseline=True)
    status(h, 0, velocity=1)
    for t in [.1, .2, .3, .4, .5, 1.3, 1.4]:
        status(h, t)
    assert not h.startup_complete
    status(h, 1.5, velocity=2)
    assert "velocity=2" in h.failure
    h = check.Hold(panel(), LENS, "left", 0.)
    status(h, 0, velocity=1)
    assert "velocity=1" in h.failure and h.startup_wait is None


def test_guidance_records_rejected_chart_and_never_counts_setup(monkeypatch):
    p = panel()
    h = check.Hold(p, LENS, "start", 0., initial_baseline=True)
    frame = image()
    good = optics.detect(optics.detector(), frame)
    small = optics.View(good.ids, (good.xy - [480, 360])*.35 + [480, 360], good.quad)
    assert LENS.inspect(small)[1] == "Move the Mac a little closer"
    clipped = optics.View(good.ids, good.xy + [400, 0], good.quad)
    assert "centre" in LENS.inspect(clipped)[1]
    monkeypatch.setattr(optics, "detect", lambda *_: small)
    for i in range(232):
        status(h, i/10, velocity=int(i in (27, 229)))
        h.picture(frame, i/10+.02)
    assert not h.done and not h.stopped() and not h.history
    assert h.diagnostics()["last_chart"]["width_px"] < 170
    assert h.diagnostics()["framing_issues"]["Move the Mac a little closer"] > 180
    assert b"Move the Mac a little closer" in p.stdin.getvalue()
    monkeypatch.setattr(optics, "detect", lambda *_: good)
    for i in range(232, 367):
        status(h, i/10)
        h.picture(frame, i/10+.02)
        if h.done:
            break
    assert h.done and h.baseline_at > 24.8 and h.history[0].time > h.baseline_at
    assert h.drift["matches"][0][0] > 24.8
    assert h.drift["span_s"] >= 10


def test_never_reposition_screen_during_a_turn(monkeypatch):
    p = panel()
    h = check.Hold(p, LENS, "left", 0.)
    frame = image()
    good = optics.detect(h.reader, frame)
    small = optics.View(good.ids, (good.xy - [480, 360])*.35 + [480, 360], good.quad)
    monkeypatch.setattr(optics, "detect", lambda *_: small)
    status(h, 8.)
    h.picture(frame, 8.02)
    assert not h.framing and not h.done
    assert b"Move the Mac" not in p.stdin.getvalue()
    assert b"fixed" in p.stdin.getvalue()


def test_held_left_uses_old_geometry_only_and_requests_just_return(monkeypatch):
    start = snapshot()
    start["drift"] = dict(span_s=10., time_s=374.)
    old = dict(motion_authorized=False, complete=False, holds=dict(start=start),
               diagnostics=[dict(step="starting view"), dict(step="left")],
               result="left stopped. velocity=1, expected 0.", axis=[0., 1., 0.])
    axis, ref = check.held_left_start(old)
    assert "tag_deg" not in ref and "drift" not in ref
    for changes in [dict(complete=True), dict(motion_authorized=True), dict(result="Other failure"),
                    dict(holds={}), dict(axis=[0., 0., 0.]), dict(diagnostics=[])]:
        with pytest.raises(ValueError):
            check.held_left_start(dict(old, **changes))
    turns = []
    def read(_, lens, name, log, origin, reference):
        assert origin is None and reference == (axis, ref["rotation"])
        turns.append(name)
        return snapshot(-7 if name == "left" else 0)
    monkeypatch.setattr(check, "measure", read)
    monkeypatch.setattr(check, "pilot_turn", lambda _, title, token: turns.append(token))
    report = dict(holds={}, changes={})
    check.left_trial(panel(), LENS, report, axis, ref)
    assert turns == ["left", 2, "centre"]
    assert report["arcs"]["left"]["pan_deg"] == pytest.approx(-7, abs=.35)
    assert report["changes"]["left"]["tag_delta_deg"] is None
    assert "adjusted_tag_deg" not in report["arcs"]["centre"]
    assert not report["arcs"]["left"]["motion_authorized"]
    assert report["return_offset"]["repeated"]
    assert abs(report["return_offset"]["pan_deg"]) < .2
    for off in [snapshot(-4), snapshot(pitch=-4), snapshot(dx=.5), dict(start, roll_deg=1.)]:
        assert not check.hinge.return_offset(axis, ref, off)["repeated"]
    json.dumps(report, allow_nan=False)
    turns.clear()
    monkeypatch.setattr(check, "measure", lambda *args: snapshot(5))
    with pytest.raises(check.Stop, match="Unexpected optical change"):
        check.left_trial(panel(), LENS, dict(holds={}, changes={}), axis, ref)
    assert not turns


def interrupted_endpoint():
    frame = image(-6)
    h = check.Hold(panel(), LENS, "left", reference=([0., 1., 0.], np.eye(3)))
    for i in range(19):
        status(h, i/10)
        h.picture(frame, i/10+.025)
    h.picture(np.zeros_like(frame), 1.85)
    assert not h.samples
    status(h, 1.9321, velocity=1)
    assert h.waiting_for_zero and not h.failure and not h.done
    return h, frame


def test_recover_endpoint_only_with_one_second_at_zero_then_entire_new_hold():
    h, frame = interrupted_endpoint()
    for i in range(20, 60):
        status(h, i/10)
        h.picture(frame, i/10+.025)
        if i < 30:
            assert not h.samples and h.waiting_for_zero
        if h.stopped():
            break
    assert h.done and h.samples[0].time >= 3 and h.samples[-1].time >= 5.3
    assert h.diagnostics()["endpoint_restart"]["zero_confirmed_s"] == 3
    assert h.diagnostics()["baseline_restart"] is None
    assert h.finish(350, 350)["duration_s"] >= 2.3


def test_reject_ambiguous_restarts_during_optical_endpoint():
    for delay, overrides in [(2., dict(velocity=1)), (2., dict(locked=0)),
                             (2., dict(steering=1)), (2.3, {}), (2.6, {})]:
        h, _ = interrupted_endpoint()
        status(h, delay, **overrides)
        assert h.failure
    for problem in ("gap", "shift", "another"):
        h, frame = interrupted_endpoint()
        status(h, 2.)
        if problem == "gap":
            status(h, 2.4)
        else:
            for i in range(21, 31):
                status(h, i/10)
            h.picture(frame if problem == "another" else image(-4), 3.02)
            if problem == "another":
                status(h, 3.1, velocity=-1)
        assert h.failure and not h.done
