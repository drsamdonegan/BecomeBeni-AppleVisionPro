"""Synthetic camera and signed headset poses on Panel's in-memory session."""
import json
import shutil

import pytest

from test_folded_pan import KEY, POWER_INFO, SID, packet
from test_pan_view import Panel
from benibridge.adaptive_model import build_library
from benibridge.check_adaptive import AdaptiveView, FreeLookView
from benibridge.pan_trial import Stop


@pytest.fixture(scope="module")
def library():
    if not shutil.which("swiftc"):
        pytest.skip("Swift compiler unavailable")
    return build_library()


def turn(t, duration):
    """Tenths of a degree, with ramps and holds between the four gestures."""
    def ramp(start):
        return min(1, max(0, (t - start) / duration))

    return round(60 * (ramp(1) - ramp(4) - ramp(7) + ramp(10)))


class TurningPanel(Panel):
    def __init__(self, library, kind=AdaptiveView):
        super().__init__()
        self.check = kind(library)
        self.head = self.check.make_peer(KEY)
        self.report["motion_authorized"] = False
        self.gap = 0.
        self.ramp = .6
        self.trajectory = turn

    def sendto(self, data, peer):
        # Preserve the signed panel handshake, camera receipts and Stop paths.
        # Replace only Panel's constant +6 degree input and re-sign the reply.
        before = len(self.pending)
        super().sendto(data, peer)
        marker = f" {self.head.prefix}60:"
        if len(self.pending) == before or marker.encode() not in self.pending[-1][:-32]:
            return
        reply = self.pending.pop()[:-32].decode().split(" ", 2)[2]
        start = self.check.countdown
        t = 0 if start is None else self.now - start
        if 4.2 <= t < 4.2 + self.gap:
            return
        self.pending.append(packet(reply.replace(marker, f" {self.head.prefix}{self.trajectory(t, self.ramp)}:")))


def assert_passive(t):
    # Panel also checks the video topic allowlist and absence of a control
    # heartbeat payload on every activated transport, including on failure.
    assert t.report["rc_hb_tx"] == 0 and t.report["motion_authorized"] is False
    assert not t.status.guard.started
    assert t.check.pair.handle is None and not t.check.pair.rows
    assert [mode for _, mode, _ in t.requests if mode is not None] == (
        [1, 0] if t.report["robot_session"] else [])
    saved = json.dumps(t.report, allow_nan=False)
    for secret in (SID, KEY.decode(), "PRIVATE", "pan1 "):
        assert secret not in saved

    def check_summary(value):
        if isinstance(value, dict):
            assert value.keys().isdisjoint({"yaw", "poses", "angles", "trace", "head_samples"})
            for child in value.values():
                check_summary(child)
        if isinstance(value, (list, tuple)):
            # A raw 15-second series would contain over 900 angles or 3000 steps.
            assert len(value) < 100
            for child in value:
                check_summary(child)

    check_summary(t.report["adaptive"])


def test_live_angles_drive_only_the_virtual_controller(monkeypatch, library):
    t = TurningPanel(library)
    t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.endpoint == "liveDone" and t.report["complete"]
    assert t.report["peaks_tenths"] == {"right": 60, "left": 60}
    assert t.report["panel"]["receipts"] > 200
    model = t.report["adaptive"]
    assert model["result"] == "measured" and model["steps"] >= 2999
    assert model["stopped_ms"] is None
    assert model["right_turns"] == model["left_turns"] == 1
    adaptive, direct = model["adaptive"], model["direct"]
    assert adaptive["crossings"] == direct["crossings"] == 2
    assert 0 < adaptive["median_crossing_ms"] < direct["median_crossing_ms"]
    assert 0 < adaptive["rms_jerk_deg_s3"] < direct["rms_jerk_deg_s3"]


def test_slow_gestures_time_the_original_three_degree_crossing(monkeypatch, library):
    t = TurningPanel(library)
    # Reaching 4° takes another third of a second. Waiting for it must not
    # move the 3° reference past the time the model crossed the same angle.
    t.ramp = 2.
    t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.report["complete"]
    model = t.report["adaptive"]
    for name in ("direct", "adaptive"):
        assert model[name]["crossings"] == 2
        assert model["model_delay_ms"] <= model[name]["median_crossing_ms"] < 400


def test_short_silence_withholds_then_resumes_with_fresh_input(monkeypatch, library):
    t = TurningPanel(library)
    t.gap = .100
    t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.endpoint == "liveDone" and t.report["complete"]
    model = t.report["adaptive"]
    assert model["result"] == "measured" and model["stopped_ms"] is None
    assert model["left_turns"] == 1
    (issued, left, right), = model["stale_intervals_ms"]
    assert left - issued == pytest.approx(75., abs=.001)
    assert 20 < model["stale_ms"] < 70
    assert model["stale_ms"] == pytest.approx(right - left, abs=.01)
    assert model["withheld_ms"] > model["stale_ms"]


def test_expired_controller_does_not_restart_when_panel_recovers(monkeypatch, library):
    t = TurningPanel(library)
    t.gap = .170
    t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.endpoint == "liveDone" and t.report["headset_complete"]
    assert t.report["panel"]["observed_ms"] >= 15000
    assert t.report["actual"]["over_limit_intervals"] == 1
    assert t.report["peaks_tenths"]["left"] == 60  # later replies arrived
    assert not t.report["complete"]
    model = t.report["adaptive"]
    assert model["result"] == "expired"
    assert 4300 <= model["stopped_ms"] < 4370
    assert model["steps"] < 900 and model["left_turns"] == 0
    (issued, left, right), = model["stale_intervals_ms"]
    assert model["stopped_ms"] == pytest.approx(issued + 145, abs=.001)
    assert left < model["stopped_ms"] < right


@pytest.mark.parametrize("scenario,message", [
    ("cancel", "Stopped by headset"),
    ("unseen", "Timed out waiting"),
    ("stop", "Stopped by headset"),
])
def test_early_exit_never_qualifies_as_measured(monkeypatch, library, scenario, message):
    t = TurningPanel(library)
    with pytest.raises(Stop, match=message):
        t.exercise(monkeypatch, scenario)
    assert_passive(t)
    assert t.endpoint == "halt" and not t.report["complete"]
    assert t.report["adaptive"]["result"] != "measured"
    if scenario == "cancel":
        assert not t.sent and not t.requests


def test_charging_blocks_countdown_before_any_gesture(monkeypatch, library):
    monkeypatch.setitem(POWER_INFO, "power_bits", 3)
    t = TurningPanel(library)
    with pytest.raises(Stop, match="Charging"):
        t.exercise(monkeypatch, "ack")
    assert t.endpoint == "halt" and not t.report["complete"]
    assert t.report["rc_hb_tx"] == 0
    assert not t.report["panel"]["countdown_started"]
    assert t.report["adaptive"]["steps"] == 0
    assert not any(mode is not None for _, mode, _ in t.requests)


def test_panel_without_gestures_is_inconclusive(monkeypatch, library):
    t = TurningPanel(library)
    t.trajectory = lambda *_: 0
    t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.endpoint == "liveDone" and t.report["headset_complete"]
    assert not t.report["complete"]
    model = t.report["adaptive"]
    assert model["left_turns"] == model["right_turns"] == 0
    assert model["result"] == "missing sustained turn"


def test_panel_receipts_do_not_start_a_turn_from_off_centre(monkeypatch, library):
    t = TurningPanel(library)
    t.trajectory = lambda *_: 60
    with pytest.raises(Stop, match="centred pose"):
        t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.report["panel"]["receipts"] > 3
    assert t.endpoint == "halt" and not t.report["complete"]
    assert not t.report["panel"]["countdown_started"]
    assert t.report["adaptive"]["steps"] == 0


def test_free_look_video_with_saturated_target_and_fast_reversals(monkeypatch, library):
    t = TurningPanel(library, FreeLookView)
    t.trajectory = lambda x, _: (0, 400, -400, 0, -400, 0, 400, 0)[int(x) % 8]
    t.exercise(monkeypatch, "ack")
    assert_passive(t)
    assert t.endpoint == "freeDone" and t.report["complete"]
    assert t.head.prefix == "f"
    assert t.report["free_look"]["reached_edges"] == {"right": True, "left": True}
    assert {"freeWait", "freeCheck", "free15", "free1", "freeDone"} <= t.phases
    assert t.report["adaptive"]["stopped_ms"] is None


@pytest.mark.parametrize("scenario,expected", [("steady", "left"), ("ack", "right")])
def test_first_pan_is_simulated_only_after_camera_closes(monkeypatch, library, scenario, expected):
    from benibridge import first_pan_replay
    t = TurningPanel(library, FreeLookView)
    t.trajectory = lambda x, _: -60 if 4.<x<6. else 60 if 10<x<12 else 0
    compare = first_pan_replay.compare

    def offline(rows, arrivals, stamped):
        assert t.status.video.closed and t.core.UCP_LEAVE in t.sent
        assert not t.status.guard.started
        return compare(rows, arrivals, stamped)

    monkeypatch.setattr(first_pan_replay, "compare", offline)
    t.exercise(monkeypatch, scenario)
    assert_passive(t)
    result = t.report["first_pan"]
    assert result["result"] == "simulation only" and not result["kernel_timing"]
    assert not t.check.observations and t.status.samples is None
    for key in ("current", "sequential"):
        assert result[key]["side"] == expected
        assert result[key]["gesture_to_decision_ms"] > 0
        # In ack the simulated speed recheck overlaps the first gesture.
        if scenario == "ack":
            assert result[key]["speed_recheck"]["completed_ms"] < result[key]["first_gesture_ms"]
    assert "observations" not in json.dumps(t.report)


def test_free_look_stop_drops_observations(monkeypatch, library):
    t = TurningPanel(library, FreeLookView)
    with pytest.raises(Stop, match="Stopped by headset"):
        t.exercise(monkeypatch, "stop")
    assert_passive(t)
    assert t.report["first_pan"] == {"result":"skipped"}
    assert not t.check.observations and t.status.samples is None


@pytest.mark.parametrize("wide,field,reason", [
    (True, "v10:0", "Wrong Beni Pan mode"),
    (False, "f10:0", "Wrong Beni Pan mode"),
    (True, "f401:0", "Invalid head angle"),
    (False, "v400:0", "Invalid head angle"),
])
def test_isolate_free_look_from_legacy_modes(wide, field, reason):
    from test_folded_pan import PEER
    h = (FreeLookView if wide else AdaptiveView)(None).make_peer(KEY)
    h.read(packet("hello"), PEER, 1.)
    token = h.ask("freeWait" if wide else "liveWait", 1.)[:-32].decode().split()[4]
    with pytest.raises(Stop, match=reason):
        h.read(packet(f"pose 1 {token} {field}"), PEER, 1.01)
