"""Hardware-free verification of the traces shown by Beni Lab."""
import json
import socket

import pytest

from benibridge.virtual_pan import Profile, RECORDED, replay, scenarios, suite, wide


def test_no_network_in_matrix_or_export(monkeypatch):
    def blocked(*args, **kwargs):
        pytest.fail("The simulation must not open any sockets")
    monkeypatch.setattr(socket, "socket", blocked)
    checks = suite()
    assert checks["total"] == sum(s["count"] for s in checks["outcomes"]) == 300
    assert checks["failures"] == []
    runs = scenarios([1287, 300])
    assert len(runs) == 8 and runs[-1]["pulses"] == []
    json.dumps(runs, allow_nan=False)
    for run in runs:
        rows = run["samples"]
        assert rows[0]["ms"] == 0 and rows[-1]["ms"] == run["duration"]
        assert all(a["ms"] < b["ms"] for a,b in zip(rows, rows[1:]))
        assert all(s["source"] <= s["ms"] for s in rows)


def test_measured_disarmed_cutoff_reproduced_within_two_pose_intervals():
    result = replay(Profile(gaps=RECORDED, mac_only=True))
    assert result["result"] == "Headset angle expired"
    assert abs(result["duration"]-1532.4) < 25
    assert not result["armed"] and not result["pulses"] and result["resets"] == 1
    assert result["samples"][-1]["source"] == -1


def test_reference_and_recovery_preserve_gesture_limits():
    normal = replay()
    recovered = replay(Profile(gaps=((880,1045),), pose_only=True))
    assert recovered["resets"] == 1 and normal["resets"] == 0
    for run in (normal, recovered):
        assert run["result"] == "Both turns"
        assert [value for _,value in run["pulses"]] == [18]*3 + [-18]*3
        assert run["pulses"][0][0] >= 3100
        assert max(s["camera"] for s in run["samples"]) == pytest.approx(1.1)
        assert run["samples"][-1]["camera"] == pytest.approx(-.7)


def test_panel_holds_last_frame_then_hides():
    run = replay(Profile(freeze_ms=2700))
    assert run["result"] == "Camera interrupted"
    assert not run["pulses"]
    frames = [s["source"] for s in run["samples"] if s["ms"] >= 2700]
    assert frames[0] > 0 and len(set(frames[:-1])) == 1 and frames[-1] == -1


def test_wide_is_separate_from_physical_controller():
    run = wide()
    lo, hi = run["limits"]
    assert not run["pulses"] and not run["armed"]
    assert -40 <= lo < -39.9 and 39.9 < hi <= 40 and abs(run["final"]) < .1
    assert run["peakError"] > 0
    limited = replay(Profile(gesture=40))
    assert limited["result"] == "Headset angle limit" and not limited["pulses"]
