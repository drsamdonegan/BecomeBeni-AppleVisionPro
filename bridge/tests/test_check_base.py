import pytest

pytest.importorskip("nebi")

from benibridge import check_base
from benibridge.feedback import ROBOT, MODE, POWER
from benibridge.pan_trial import Guard, Stop
from test_folded_pan import BODY, MANUAL, POWER_INFO, encode
from test_pan_reverse import active, bench


def observe(monkeypatch, speeds, skip=(), invalid_mode=None):
    g = Guard()
    def fake(address, path, output, *, request_video, observe, sample_seconds, stop_requested):
        assert not request_video and output is None and sample_seconds == 40
        for i in range(400):
            if i in skip:
                continue
            now = i/10
            for topic, fields in [(ROBOT, dict(BODY, velocity=speeds.get(i, 0))),
                                  (MODE, dict(MANUAL, is_locked=int(i != invalid_mode))),
                                  (POWER, POWER_INFO)]:
                observe(topic, encode(g, topic, fields), now)
                if stop_requested():
                    return
    monkeypatch.setattr(check_base.paired, "run", fake)
    monkeypatch.setattr(check_base.time, "monotonic", lambda: 40.)
    return check_base.measure("fake")


def test_observation_classifies_adjacent_and_unresolved_speed(monkeypatch):
    result = observe(monkeypatch, {1: 1, 10: -1, 11: -1, 399: 1})
    assert result["complete"] and result["motion_authorized"] is False
    assert [e["context"] for e in result["speed_events"]] == [
        "zero before and after", "adjacent nonzero reading",
        "adjacent nonzero reading", "incomplete context"]
    assert result["joint_samples"] == 0
    assert len(result["samples"]) == 400


def test_gap_cannot_support_isolated_reading(monkeypatch):
    result = observe(monkeypatch, {10: 1}, skip={11, 12})
    assert not result["complete"]
    assert result["speed_events"][0]["context"] == "incomplete context"


def test_sampled_gap_excludes_pre_begin_reports_without_resetting_link_history():
    guard = Guard()
    guard.body_trace = []
    body = encode(guard, ROBOT, BODY)
    for stamp in (0., .394):
        guard.observe(ROBOT, body, stamp)
    guard.body_trace.clear()
    assert check_base.history(guard, .4)["sampled_gap_ms"] is None
    guard.observe(ROBOT, body, .500)
    assert check_base.history(guard, .4)["sampled_gap_ms"] is None
    for stamp in (.600, .790, .872):
        guard.observe(ROBOT, body, stamp)
    result = check_base.history(guard, .4)
    assert result["sampled_gap_ms"] == 190
    assert result["body_gap_ms"] == 394


def test_no_clearance_for_clean_or_aborted_trace(monkeypatch):
    result = observe(monkeypatch, {})
    assert result["complete"] and not result["speed_events"]
    assert not result["motion_authorized"]
    for result in [observe(monkeypatch, {8: 2}), observe(monkeypatch, {}, invalid_mode=8)]:
        assert not result["complete"] and result["fault"] and len(result["samples"]) == 9


@pytest.mark.parametrize("speed", [-1, 1])
def test_reversal_stops_on_first_nonzero_before_left(speed):
    # Reproduce the 16:34 stop with 1.1° right response and no new movement.
    b = bench()
    b.guard.body_trace = []
    b.run(5.9, gain=11/18)
    assert b.trial.stage == "center" and b.trial.position == 11
    b.guard.sample(ROBOT, dict(BODY, velocity=speed, gimbal_angle=b.guard.body_yaw), 5.9)
    with pytest.raises(Stop, match="Body velocity"):
        b.run(gain=1)
    assert active(b) == [6]*3 and not b.trial.summary()["comparable"]
    events = check_base.history(b.guard, 0)["speed_events"]
    assert events == [dict(ms=5900, cm_s=speed, context="incomplete context")]
    with pytest.raises(Stop, match="Body velocity"):
        b.trial.command(5.91, b.guard)
