"""Position comparison with a synthetic clock and owner status only."""
import json
from unittest.mock import MagicMock

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from benibridge import check_position as check
from benibridge.feedback import MODE, POWER, ROBOT
from benibridge.pan_trial import Guard
from test_folded_pan import BODY, MANUAL, POWER_INFO, encode


def simulate(monkeypatch, speeds=None, *, fault=None):
    g, cues = Guard(), []
    now = 0
    monkeypatch.setattr(check.time, "monotonic", lambda: now)

    def run(address, path, output, *, request_video, observe, sample_seconds, stop_requested):
        nonlocal now
        assert address == "mock" and path == check.pilot.PROFILE
        assert output is None and request_video is False and sample_seconds == 68
        assert observe.__self__.guard.started is False
        for i in range(681):
            now = i/10
            if fault == "cancel" and i == 100:
                raise KeyboardInterrupt
            if fault == "gap" and 350 <= i < 354:
                continue
            mode = dict(MANUAL, is_locked=int(fault != "unlock" or i != 110))
            if fault != "late" or i > 80:
                observe(MODE, encode(g, MODE, mode), now)
            if i % 10 == 0:
                observe(POWER, encode(g, POWER, POWER_INFO), now)
            body = dict(BODY, velocity=(speeds or {}).get(i, 0))
            if fault != "absent":
                cm = 75 if i//130 in (1, 3) else 230
                body.update(obstacle_dis={"invalid": 65535, "zero": 0}.get(fault, cm),
                            trip_odom_dis=2.25, session_odom_dis=float("nan"))
            observe(ROBOT, encode(g, ROBOT, body), now)
            assert not observe.__self__.guard.started
            if stop_requested():
                return
        pytest.fail("did not terminate")

    monkeypatch.setattr(check.paired, "run", run)
    result = check.measure("mock", lambda i, place: cues.append((i, place)))
    json.dumps(result, allow_nan=False)
    assert not result["motion_authorized"]
    return result, cues


def test_stationary_windows_exclude_transitions_and_keep_both_signs(monkeypatch):
    r, cues = simulate(monkeypatch, {49: 1, 50: -1, 130: -1, 181: 1, 182: 1, 519: -1})
    assert r["complete"] and cues == list(enumerate(("side", "front", "side", "front", "side")))
    assert r["cue_ms"] == [0, 13000, 26000, 39000, 52000]
    assert [h["nonzero"] for h in r["holds"]] == [1, 2, 0, 1, 0]
    assert [h["samples"] for h in r["holds"]] == [80]*5
    assert len(r["base"]["speed_events"]) == 6
    assert r["groups"]["front"]["positive"] == 2
    assert r["groups"]["front"]["negative"] == 1
    assert r["groups"]["front"]["median_cm"] == 75
    assert r["groups"]["side"]["median_cm"] == 230
    assert r["odometry"]["session"]["range_mm"] is None
    assert r["odometry"]["trip"]["range_mm"] == 0


@pytest.mark.parametrize("issue", ["absent", "invalid"])
def test_unavailable_distance_never_counts_as_zero(monkeypatch, issue):
    r, _ = simulate(monkeypatch, fault=issue)
    assert r["complete"]
    assert all(group["median_cm"] is None and group["reported_distances"] == 0
               for group in r["groups"].values())


def test_constant_zero_is_retained_without_claiming_range(monkeypatch):
    r, _ = simulate(monkeypatch, fault="zero")
    assert r["complete"] and all(cm == 0 for _, cm in r["obstacle_ms_cm"])
    for group in [*r["holds"], *r["groups"].values()]:
        assert group["median_cm"] is None and group["range_state"] == "all zero"
        assert group["reported_distances"] == group["samples"]


@pytest.mark.parametrize("issue", ["cancel", "gap", "late", "unlock"])
def test_interrupted_status_cannot_pass(monkeypatch, issue):
    r, cues = simulate(monkeypatch, fault=issue)
    assert not r["complete"]
    if issue in ("cancel", "unlock"):
        assert len(cues) == 1 and r["fault"]


def test_higher_speed_ends_check_and_preserves_reading(monkeypatch):
    r, cues = simulate(monkeypatch, {120: 2})
    assert len(cues) == 1 and not r["complete"]
    assert r["fault"] == "Body velocity 2 cm/s"
    assert r["base"]["samples"][-1][1] == 2


def test_report_is_private_and_spoken_cues_use_fixed_text(monkeypatch, tmp_path):
    r, _ = simulate(monkeypatch)
    monkeypatch.setattr("builtins.input", lambda _: "")
    monkeypatch.setattr(check.pilot, "hotspot_address", lambda: "mock")
    voice = MagicMock()
    monkeypatch.setattr(check, "subprocess", voice)
    check.main(tmp_path)
    p, = tmp_path.iterdir()
    assert not p.stat().st_mode & 0o077 and json.loads(p.read_text()) == r
    assert [call.args[0] for call in voice.Popen.call_args_list] == [
        ["/usr/bin/say", "Stand to the side." if i%2 == 0 else "Stand in front."] for i in range(5)]
