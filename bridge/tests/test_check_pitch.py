"""Standing pitch observation with a synthetic clock and owner status only."""
import builtins
import json

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from benibridge import check_pitch as check
from benibridge.feedback import Feedback, MODE, POWER, ROBOT

STANDING = dict(robot_state=3, velocity=0, pitch_angle=-8, roll_angle=-5,
                gimbal_angle=-337, abnormal_flags=0, height=16,
                trip_odom_dis=2.25, session_odom_dis=0.5)
MANUAL = dict(current_mode=1, sub_mode=0, is_locked=0, is_paused=0, ego_active=0,
              sub_mode_state=bytes(14))
POWER_INFO = dict(soc=72, power_bits=0, abnormal_flags=0)
TYPES = Feedback().types


def encode(topic, fields):
    msg = TYPES[topic]()
    for key, val in fields.items():
        setattr(msg.data, key, val)
    return msg.SerializeToString()


def session(monkeypatch, body, *, ticks=200, skip=(), cancel=None, garbage=None):
    """body(i) gives the body fields for tick i at 10 Hz."""
    now = 100.
    monkeypatch.setattr(check.time, "monotonic", lambda: now)

    def run(address, path, output, *, request_video, observe, sample_seconds, stop_requested):
        nonlocal now
        assert address == "mock" and path == check.pilot.PROFILE
        assert output is None and request_video is False and sample_seconds == check.HOLD+6
        for i in range(ticks):
            now = 100+i/10
            if i == cancel:
                raise KeyboardInterrupt
            observe(MODE, encode(MODE, MANUAL), now)
            if i % 10 == 0:
                observe(POWER, encode(POWER, POWER_INFO), now)
            observe("device/status/camera/status", b"\xff\xff", now)
            if i not in skip:
                observe(ROBOT, b"\xff" if i == garbage else encode(ROBOT, body(i)), now)
            if stop_requested():
                return
    monkeypatch.setattr(check.paired, "run", run)
    hold = check.measure("mock", "level")
    json.dumps(hold, allow_nan=False)
    return hold


def test_standing_hold_records_sway_speed_and_travel(monkeypatch):
    def body(i):
        return dict(STANDING, pitch_angle=-8+(i % 3), velocity=(-2, 0, 0, 1)[i % 4],
                    trip_odom_dis=2.25+i*.0005)
    h = session(monkeypatch, body)
    assert h["complete"] and h["standing"] and h["issue"] is None
    assert h["samples"] == 81 and h["seconds"] == 8.0 and h["states"] == {"3": 81}
    assert h["pitch_deg"] == dict(median=-0.7, min=-0.8, max=-0.6, samples=81)
    assert h["speed_cm_s"]["min"] == -2 and h["speed_cm_s"]["max"] == 1
    assert h["speed_cm_s"]["nonzero"] == 41
    assert h["trip"] == dict(range_mm=40.0, net_mm=40.0)
    assert h["session"] == dict(range_mm=0.0, net_mm=0.0)
    assert h["modes"] == [dict(mode=1, sub_mode=0, locked=0, paused=0, steering=0, reports=81)]
    assert h["battery_pct"] == 72 and h["joint_samples"] == 0
    assert h["rows"][0] == [0, 3, -2, -8, -5, -337, 16, 2.25, 0.5]


def test_folding_during_the_hold_is_reported_not_hidden(monkeypatch):
    h = session(monkeypatch, lambda i: dict(STANDING, robot_state=3 if i < 40 else 0))
    assert h["complete"] and not h["standing"] and h["states"] == {"0": 41, "3": 40}


@pytest.mark.parametrize("fault", ["gap", "garbage", "short", "cancel", "silent"])
def test_incomplete_status_never_counts_as_a_hold(monkeypatch, fault):
    h = session(monkeypatch, lambda i: STANDING,
                skip=range(20, 25) if fault == "gap" else range(0, 999) if fault == "silent" else (),
                garbage=30 if fault == "garbage" else None,
                ticks=50 if fault == "short" else 200, cancel=30 if fault == "cancel" else None)
    assert not h["complete"]
    assert (h["issue"] == "Stopped by operator") == (fault == "cancel")
    assert (h["samples"] == 0) == (fault == "silent")


def test_missing_optional_fields_stay_absent(monkeypatch):
    plain = {k: v for k, v in STANDING.items() if k not in ("height", "trip_odom_dis", "session_odom_dis")}
    h = session(monkeypatch, lambda i: dict(plain, session_odom_dis=float("nan")))
    assert h["complete"] and h["trip"] is None and h["session"] is None and h["height"] is None


def hold(step, pitch, **changes):
    row = dict(step=step, complete=True, standing=True, issue=None, states={"3": 81},
               abnormal_flags={}, pitch_deg=dict(median=pitch, min=pitch-.3, max=pitch+.4, samples=81),
               speed_cm_s=dict(min=-2, max=3, nonzero=20, samples=80, mean_abs=.4),
               trip=dict(range_mm=12., net_mm=-7.), session=None)
    row.update(changes)
    return row


def test_comparison_reports_sign_return_and_standing_noise():
    r = check.compare([hold("level", -.8), hold("up", 4.4), hold("down", -5.9), hold("return", -.5)])
    assert r["pitch_change_deg"] == dict(up=5.2, down=-5.1, **{"return": .3})
    assert r["sway_deg"] == .7 and r["largest_net_travel_mm"] == 7.
    assert r["standing_speed"] == dict(min_cm_s=-2, max_cm_s=3, nonzero_pct=25.)
    assert "Looking up read positive." in r["findings"][0]
    assert r["findings"][1] == "Return to level repeated within one degree."


def test_comparison_never_claims_a_tilt_from_small_or_missing_changes():
    r = check.compare([hold("level", -.8), hold("up", -.6), hold("down", -.9)])
    assert "did not hold a change" in r["findings"][0]
    r = check.compare([hold("level", -.8), hold("up", 3.), hold("down", .9)])
    assert "small or one sided" in r["findings"][0]
    r = check.compare([hold("level", -.8, standing=False, states={"0": 81}), hold("up", 5.)])
    assert r["pitch_change_deg"] == {} and "No standing level reference" in r["findings"][-1]
    assert check.compare([])["findings"] == ["No standing level reference. Nothing else can be compared."]


def test_full_sequence_writes_one_private_report(monkeypatch, tmp_path):
    real = check.measure
    replies = iter(["y", "y", "y", "y"])
    pitches = iter([-8, 44, -59, -6])
    monkeypatch.setattr(builtins, "input", lambda prompt: next(replies))
    monkeypatch.setattr(check.pilot, "hotspot_address", lambda: "mock")
    monkeypatch.setattr(check.time, "sleep", lambda s: None)

    def measure(address, name):
        pitch = next(pitches)
        now = 100.
        monkeypatch.setattr(check.time, "monotonic", lambda: now)

        def run(address, path, output, *, request_video, observe, sample_seconds, stop_requested):
            nonlocal now
            for i in range(200):
                now = 100+i/10
                observe(ROBOT, encode(ROBOT, dict(STANDING, pitch_angle=pitch)), now)
                if stop_requested():
                    return
        monkeypatch.setattr(check.paired, "run", run)
        return real(address, name)
    monkeypatch.setattr(check, "measure", measure)
    assert check.main(tmp_path) == 0
    files = list(tmp_path.glob("Beni-pitch-*.json"))
    assert len(files) == 1 and files[0].stat().st_mode & 0o777 == 0o600
    report = json.loads(files[0].read_text())
    assert report["complete"] and report["motion_authorized"] is False
    assert [h["step"] for h in report["holds"]] == ["level", "up", "down", "return"]
    assert report["operator"] == dict(level=True, up=True, down=True, **{"return": True})
    assert report["comparison"]["pitch_change_deg"] == dict(up=5.2, down=-5.1, **{"return": .2})


@pytest.mark.parametrize("answers,holds,text", [
    (["q"], 0, "Stopped by operator."),
    (["n"], 0, "Beni was not standing and steady. No status session opened."),
    (["y", "q"], 1, "Stopped by operator."),
])
def test_operator_can_end_before_any_session(monkeypatch, tmp_path, answers, holds, text):
    replies = iter(answers)
    monkeypatch.setattr(builtins, "input", lambda prompt: next(replies))
    monkeypatch.setattr(check.pilot, "hotspot_address", lambda: "mock")
    monkeypatch.setattr(check.time, "sleep", lambda s: None)
    monkeypatch.setattr(check, "measure", lambda address, name: hold(name, -.8) | dict(samples=81))
    assert check.main(tmp_path) == 1
    report = json.loads(next(tmp_path.glob("Beni-pitch-*.json")).read_text())
    assert len(report["holds"]) == holds and report["result"] == text and not report["complete"]


def test_sequence_ends_when_beni_folds_after_pilot_closes(monkeypatch, tmp_path):
    replies = iter(["y", "y", "y", "y"])
    rows = iter([hold("level", -.8) | dict(samples=81),
                 hold("up", -.8, standing=False, states={"0": 81}) | dict(samples=81)])
    monkeypatch.setattr(builtins, "input", lambda prompt: next(replies))
    monkeypatch.setattr(check.pilot, "hotspot_address", lambda: "mock")
    monkeypatch.setattr(check.time, "sleep", lambda s: None)
    monkeypatch.setattr(check, "measure", lambda address, name: next(rows))
    assert check.main(tmp_path) == 1
    report = json.loads(next(tmp_path.glob("Beni-pitch-*.json")).read_text())
    assert report["result"] == "Ended at up. Beni was not standing after Pilot closed."
    assert len(report["holds"]) == 2


def test_module_has_no_command_or_video_path():
    source = open(check.__file__, encoding="utf8").read()
    assert "request_video=False" in source and "request_video=True" not in source
    for word in ("heartbeat", "folded_pan", "pan_trial", "socket", ".send("):
        assert word not in source
