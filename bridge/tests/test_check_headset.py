import asyncio
import sys

import pytest

from benibridge import check_headset, pilot, server, wire
from benibridge.safety import SafetyController
from benibridge.robot_link.preview import PreviewLink


@pytest.mark.parametrize("value", ["10.0.1.4", "192.168.7.0", "192.168.7.255",
                                   "192.168.7.1", "192.168.7.19", "::1", "localhost"])
def test_only_distinct_hotspot_client_accepted(value, monkeypatch):
    monkeypatch.setattr(pilot, "route_source", lambda *_: "192.168.7.19")
    with pytest.raises(ValueError):
        check_headset.addresses(value)
    assert check_headset.addresses("192.168.7.20") == ("192.168.7.19", "192.168.7.20")


@pytest.mark.parametrize("mac,viewer_route", [("10.1.0.3", "10.1.0.3"), ("192.168.7.19", "10.1.0.3")])
def test_misrouted_viewer_never_opens_camera(monkeypatch, mac, viewer_route):
    monkeypatch.setattr(pilot, "route_source",
                        lambda ip, _: mac if ip == pilot.BENI_HOTSPOT else viewer_route)
    with pytest.raises(ValueError, match="Join the Mac"):
        check_headset.addresses("192.168.7.20")


@pytest.mark.parametrize("idle,duration,reason", [
    (0, 0, "packets stopped"), (5, 0, "check complete"), (0, None, "packets stopped")])
def test_bounded_headset_test_stops_and_releases(monkeypatch, idle, duration, reason):
    closed = []
    messages = []
    counters = {}

    async def simulated(link, safety, **kw):
        assert not link.permits_motion() and not link.allows_action()
        assert link._command == [sys.executable, "-m", "benibridge.paired", pilot.BENI_HOTSPOT,
                                str(pilot.PROFILE), "--request-video"]
        assert kw["host"] == "192.168.7.19" and kw["port"] == server.DEFAULT_PORT
        assert kw["headset_ip"] == "192.168.7.20"
        assert not kw["advertise"] and kw["wait_for_headset_s"] == 120
        kw["stats"].update(control_rx=50, frames_tx=40, keyframes_tx=1)
        try:
            await asyncio.Event().wait()
        finally:
            closed.append(True)

    monkeypatch.setattr(server, "run", simulated)
    asyncio.run(check_headset.trial("192.168.7.19", "192.168.7.20", counters,
                                    messages.append, duration=duration, idle=idle))
    assert reason in messages[-1]
    assert closed == [True]
    assert "frames submitted=40" in check_headset.counts(counters)


@pytest.mark.parametrize("stream,expected", [
    (False, "No valid headset packets"), (True, "No video frames sent")])
def test_diagnostic_distinguishes_headset_and_camera_failure(monkeypatch, tmp_path, stream, expected):
    profile = tmp_path / "pair.json"
    profile.touch()
    monkeypatch.setattr(pilot, "PROFILE", profile)
    monkeypatch.setattr(check_headset, "verify", lambda *_: None)
    monkeypatch.setattr("builtins.input", lambda _: "192.168.7.20")
    monkeypatch.setattr(pilot, "route_source", lambda *_: "192.168.7.19")

    async def failed(link, safety, **kw):
        assert isinstance(link, PreviewLink)
        kw["stats"].update(control_rx=int(stream))
        raise RuntimeError("a private error")

    monkeypatch.setattr(server, "run", failed)
    result = tmp_path / "diagnostics.txt"
    assert check_headset.main(result) == 1
    report = result.read_text()
    assert expected in report
    assert "private" not in report and "192.168." not in report and str(profile) not in report


def test_no_peer_diagnoses_traffic_without_accepting_it():
    stats = {}
    listener = server.Bridge(PreviewLink([]), SafetyController(), "192.168.7.2", stats)
    peer = ("192.168.7.2", 55111)
    assert "No packets" in check_headset.no_peer(stats)
    listener.datagram_received(b"invalid", peer)
    assert "No compatible" in check_headset.no_peer(stats)
    accepted = wire.Control(1, 20_000, flags=wire.FLAG_REQUEST_KEYFRAME).encode()
    listener.datagram_received(accepted, ("192.168.7.55", 55111))
    assert "different address" in check_headset.no_peer(stats)
    listener.datagram_received(wire.Control(1, 20_000, flags=wire.FLAG_ARMED).encode(), peer)
    assert "Release" in check_headset.no_peer(stats)
    assert not listener.headset_joined.is_set() and stats["control_rx"] == 0
    assert stats["datagrams_rx"] == 3 and stats["control_bad"] == 1
    assert stats["non_neutral"] == stats["other_address"] == 1
    listener.datagram_received(accepted, peer)
    assert listener.headset_joined.is_set() and stats["control_rx"] == 1
    assert stats["key_requests_rx"] == 1
    assert "192.168." not in check_headset.counts(stats)


def test_echo_is_one_target_and_only_while_routes_match(monkeypatch):
    import subprocess
    from unittest.mock import Mock

    peer = "192.168.7.2"
    local = "192.168.7.19"
    ping = Mock(return_value=subprocess.CompletedProcess([], 0))
    monkeypatch.setattr(check_headset.sys, "platform", "darwin")
    monkeypatch.setattr(subprocess, "run", ping)
    monkeypatch.setattr(pilot, "route_source", lambda *_: "10.0.0.3")
    check_headset.check_return_path(local, peer)
    ping.assert_not_called()
    monkeypatch.setattr(pilot, "route_source", lambda *_: local)
    assert "answered" in check_headset.check_return_path(local, peer)
    assert ping.call_args.args[0] == ["/sbin/ping", "-n", "-c", "1", "-W", "1000", "-S", local, peer]
    ping.assert_called_once()


def test_native_viewer_sends_full_frame_and_only_neutral_heartbeats(monkeypatch, tmp_path, capsys):
    profile = tmp_path / "pair.json"
    profile.touch()
    monkeypatch.setattr(pilot, "PROFILE", profile)
    monkeypatch.setattr(check_headset, "verify", lambda *_: None)
    monkeypatch.setattr("builtins.input", lambda _: "192.168.7.20")
    monkeypatch.setattr(pilot, "route_source", lambda *_: "192.168.7.19")

    async def simulated(link, safety, **kw):
        assert link.look is None and not link.permits_motion()
        listener = server.Bridge(link, safety, kw["headset_ip"], kw["stats"])
        # Same bytes as PreviewSession.heartbeat(seq 1, t 1, keyframe requested).
        data = bytes.fromhex("42460101010000000100000000000000240000000000000000000000")
        listener.datagram_received(data, ("192.168.7.20", 55111))
        assert listener.headset_joined.is_set()
        assert kw["stats"]["key_requests_rx"] == 1
        kw["stats"]["frames_tx"] = 1

    monkeypatch.setattr(server, "run", simulated)
    report = tmp_path / "look.txt"
    with pytest.raises(ValueError):
        check_headset.main(report, look=True, native=True)
    assert check_headset.main(report, view=True, native=True) == 0
    message = capsys.readouterr().out
    assert "Open live view" in message and "BecomeBeni" not in message
    assert "192.168." not in report.read_text()


def test_native_progress_is_not_a_heartbeat_or_control():
    from benibridge.robot_link.resilient import ResilientPreview
    stats = {}
    peer = ("127.0.0.1", 55111)
    listener = server.Bridge(ResilientPreview([]), SafetyController(), peer[0], stats)
    data = bytes.fromhex("42460106320000000a0000001400000012000000100000000f00000029000000")
    listener.datagram_received(data, peer)
    assert "replies" not in stats and not listener.headset_joined.is_set()
    listener.datagram_received(wire.Control(50, 100, flags=wire.FLAG_INHIBIT_HEAD).encode(), peer)
    seen = listener._client_seen
    for packet, addr in [(data, ("127.0.0.1", 55112)), (data[:-1], peer),
                         (data[:4] + bytes(4) + data[8:], peer),
                         (data[:24] + bytes([40]) + data[25:], peer)]:
        listener.datagram_received(packet, addr)
        assert "replies" not in stats
    listener.datagram_received(data, peer)
    assert listener._client_seen == seen and listener.safety.last_seq == 50
    assert stats["control_rx"] == 1 and stats["visible_updates"] == 15
    assert "median to texture=41 ms" in check_headset.headset_report(stats)
