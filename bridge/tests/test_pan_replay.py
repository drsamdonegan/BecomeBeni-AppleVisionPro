"""Real timing logic and synthetic signed inputs, with no physical endpoints."""
from contextlib import contextmanager
from copy import deepcopy
import json
from unittest.mock import MagicMock

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")

from benibridge import check_pan_link as link, pan_replay
from benibridge.check_pan_sim import Rehearsal
from benibridge.feedback import ROBOT
from benibridge.pan_trial import Stop
from test_pan_both import Both, KEY, SID


def run(monkeypatch, scenario="steady"):
    b = Both()
    b.check = Rehearsal()
    report = b.run(monkeypatch, scenario)
    report["motion_authorized"] = False
    return b.check, report


def test_controller_finishes_without_modifying_live_status(monkeypatch):
    check, report = run(monkeypatch)
    assert report["complete"] and report["rc_hb_tx"] == 0
    assert report["actual"]["extra_requests"] == 0
    trace = deepcopy(check.trace)
    result = pan_replay.compare(check.trace)
    assert check.trace == trace
    assert len(result["cases"]) == result["completed"] == 18 and not result["stops"]
    for case in result["cases"]:
        assert [side for _, side in case["virtual_pulses_ms"]] == ["right"]*3 + ["left"]*3
        assert case["longest_center_ms"] >= 1000
        assert case["estimated_steps"][0]["delta_tenths"] == case["right_tenths"]
        assert case["estimated_steps"][1]["delta_tenths"] == -case["left_tenths"]
    assert all(row[-1] == -337 for row in report["base"]["samples"])
    check.analyse(report)
    assert report["simulation"] == result and not check.trace


@pytest.mark.parametrize("scenario,reason", [
    ("speed", "Body velocity 1 cm/s"), ("slow", "Headset angle expired"),
    ("gap", "Robot status expired")])
def test_controller_would_stop_but_collection_continues(monkeypatch, scenario, reason):
    check, report = run(monkeypatch, scenario)
    assert report["headset_complete"] and not report["rc_hb_tx"]
    check.analyse(report)
    assert report["simulation"]["stops"] == {reason: 18}
    assert all("left" not in [side for _, side in case["virtual_pulses_ms"]]
               for case in report["simulation"]["cases"])


def test_terminal_abort_never_runs_a_model_and_drops_angles(monkeypatch):
    b = Both()
    b.check = Rehearsal()
    with pytest.raises(Stop, match="Stopped by headset"):
        b.run(monkeypatch, "stop")
    b.report["motion_authorized"] = False
    b.report["failure"] = "Stopped in Terminal"
    assert b.check.trace
    b.check.analyse(b.report)
    assert not b.check.trace and b.report["simulation"] == {"result": "skipped"}


def test_headset_dropout_during_last_cue_keeps_partial_replay(monkeypatch):
    b = Both()
    b.check = Rehearsal()
    with pytest.raises(Stop, match="Stopped by headset") as error:
        b.run(monkeypatch, "late-stop")
    report = b.report
    report.update(motion_authorized=False, failure=str(error.value))
    b.check.analyse(report)
    assert not report["complete"] and not report["headset_complete"]
    assert not b.check.trace and not report["rc_hb_tx"]
    assert report["simulation"]["result"] == "partial observation"
    assert report["simulation"]["stops"] == {"Body velocity 1 cm/s": 18}
    assert report["actual"]["final_angle_age_ms"] > 280
    assert all(g["held"] for g in report["gestures"].values())
    assert all(not c["virtual_pulses_ms"] or all(s == "right" for _, s in c["virtual_pulses_ms"])
               for c in report["simulation"]["cases"])


def test_headset_stop_before_begin_skips_analysis(monkeypatch):
    b = Both()
    b.check = Rehearsal()
    with pytest.raises(Stop, match="Stopped by headset") as error:
        b.run(monkeypatch, "cancel")
    b.report.update(motion_authorized=False, failure=str(error.value))
    b.check.analyse(b.report)
    assert not b.sent and b.report["simulation"]["result"] == "skipped"


def test_truncated_trace_never_invents_an_absent_turn(monkeypatch):
    check, report = run(monkeypatch)
    check.trace = [row for row in check.trace if row[0] < check.cue_at+8]
    report.update(headset_complete=False, complete=False, failure="Headset link interrupted during check")
    check.analyse(report)
    assert report["gestures"]["left"]["samples"] == 0
    assert not report["gestures"]["left"]["held"]
    assert report["simulation"]["stops"] == {"Observation ended during left": 18}


@pytest.mark.parametrize("kind,reason", [
    ("delay", "Delayed robot packet"), ("held", "Radio gap during tracking"),
    ("missing", "No accepted left gesture"), ("idle", "Centre hold incomplete")])
def test_no_false_success_with_a_gap_or_missing_turn(monkeypatch, kind, reason):
    check, _ = run(monkeypatch)
    trace = []
    for now, pose, samples, auth, held, delay in check.trace:
        elapsed = now-check.cue_at
        if elapsed > 2:
            delay = kind == "delay"
            held = kind == "held"
        if pose and elapsed > 5 and kind in ("missing", "idle"):
            pose = (pose[0], 0 if kind == "missing" else 60)
        trace.append((now, pose, samples, auth, held, delay))
    result = pan_replay.replay(trace, 17, 23, 95)
    assert result["reason"] == reason and not result["completed"]


def test_setup_does_not_request_a_gesture_until_zero_and_center(monkeypatch):
    check, _ = run(monkeypatch)
    first = next(t for _, _, rows, *_ in check.trace for topic, _, t in rows if topic == ROBOT)
    assert check.cue_at-first >= 1.95
    assert check.cue_at-first <= 2.1


def test_repeated_short_delays_break_center_without_a_full_link_expiry(monkeypatch):
    check, _ = run(monkeypatch)
    trace = []
    for now, pose, *rest in check.trace:
        elapsed = now-check.cue_at
        if 5 <= elapsed < 10 and elapsed % .5 < .085:
            pose = None
        trace.append((now, pose, *rest))
    result = pan_replay.replay(trace, 17, 23, 95)
    assert result["reason"] == "Centre hold incomplete"
    assert 0 < result["longest_center_ms"] < 1000
    assert result["center_age_resets"] >= 8
    scores = pan_replay.score_cues(trace, check.cue_at)
    assert scores["right"]["held"] and scores["left"]["held"]
    assert not scores["center"]["held"] and scores["center"]["in_band_ms"] > 4000
    assert scores["center"]["freshness_resets"] >= 8


def test_sim_launch_closes_both_sockets_before_replay(monkeypatch, tmp_path):
    b = Both()
    b.scenario, b.check = "steady", Rehearsal()
    b.bind = lambda endpoint: None
    b.setblocking = lambda enabled: None
    events = []

    @contextmanager
    def fake_socket(*_):
        yield b
        events.append("headset closed")

    @contextmanager
    def passive(source):
        assert source == "192.168.7.19"
        yield b.status
        assert b.core.UCP_LEAVE in b.sent
        events.append("status closed")

    def compare(trace):
        assert trace and events == ["status closed", "headset closed"]
        events.append("simulation")
        return {"completed": 0, "stops": {}, "cases": []}

    monkeypatch.setattr(link.socket, "socket", fake_socket)
    monkeypatch.setattr(link.select, "select", b.select)
    monkeypatch.setattr(link.time, "monotonic", lambda: b.now)
    monkeypatch.setattr(link, "load_key", lambda: b"b"*32)
    monkeypatch.setattr(link, "short_key", lambda *_: KEY)
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: "192.168.7.19")
    monkeypatch.setattr(link, "ReverseCue", MagicMock())
    monkeypatch.setattr("builtins.input", lambda _: "SIM")
    monkeypatch.setattr(pan_replay, "compare", compare)
    link.main(tmp_path, status_factory=passive, rehearsal=b.check)
    assert events[-1] == "simulation" and not b.check.trace
    p, = tmp_path.iterdir()
    assert p.name.startswith("Beni-pan-sim-") and not p.stat().st_mode & 0o077
    r = json.loads(p.read_text())
    assert "simulation" in r and not r["motion_authorized"] and not r["rc_hb_tx"]
    assert SID not in p.read_text() and "trace" not in p.read_text()
    assert b.topics == [b.core.TOPIC_SEC_APP]*2 and not b.status.guard.started
