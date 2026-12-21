import asyncio
from dataclasses import replace
import struct
import time

import pytest

from benibridge import check_look_timing as trial, check_timing, server, wire
from benibridge.safety import SafetyController


def receipt(rx, number=42, *, elapsed=45_000, rtt=4_000, hidden=False):
    return wire.PanelReceipt(8, number, rx, elapsed, rtt, hidden)


def test_wire_bytes_match_swift_and_cannot_become_control():
    raw = bytes.fromhex("42460107080000002a00000040420f000000000050340300a00f000001")
    assert wire.PanelReceipt.decode(raw) == receipt(1_000_000, elapsed=210_000, hidden=True)
    with pytest.raises(wire.WireError):
        wire.Control.decode(raw, strict=True)
    for broken in (raw[:-1], raw + b"\x00", raw[:-1] + b"\x02", raw[:20] + bytes(4) + raw[24:]):
        with pytest.raises(wire.WireError):
            wire.PanelReceipt.decode(broken)


def test_fragment_timing_opt_in_and_consistent_identity():
    frame = wire.fragment_frame(2, b"xy", True, 345, max_payload=1)
    assert all(f.encode()[12] == 1 for f in frame)
    a, b = wire.fragment_frame(2, b"xy", True, 345, max_payload=1, request_receipt=True)
    assert a.encode()[12] == 3
    assert wire.VideoFragment.decode(b.encode()) == b
    for wrong in (frame[1], replace(b, bridge_rx_us=346), replace(b, keyframe=False)):
        assembler = wire.Reassembler()
        assert assembler.push(a) is None
        assert assembler.push(wrong) is None
        assert assembler.dropped == 1
        assert assembler.push(b) is None
        assert assembler.push(a) == (b"xy", True)


def test_reports_do_not_claim_peer_keep_session_alive_or_change_controls():
    link = trial.TimedPreview([])
    link.panel_probe = probe = trial.PanelProbe()
    peer = ("192.168.7.2", 51234)
    listener = server.Bridge(link, SafetyController(), peer[0])
    rx = server.now_us() - 60_000
    probe.sent(42, rx, rx + 10_000)
    data = struct.pack("<HBBIIQIIB", wire.MAGIC, 1, 7, 8, 42, rx, 45_000, 4_000, 0)
    listener.datagram_received(data, peer)
    assert not probe.visible and not listener.headset_joined.is_set()
    listener.datagram_received(wire.Control(8, 1000, flags=wire.FLAG_INHIBIT_HEAD).encode(), peer)
    seen = listener._client_seen
    for packet, addr in [(data, (peer[0], 51235)), (data, ("192.168.7.3", peer[1])),
                         (data[:4] + bytes(4) + data[8:], peer), (data[:-1], peer)]:
        listener.datagram_received(packet, addr)
        assert not probe.visible
    listener.datagram_received(data, peer)
    assert probe.visible == {rx: (rx + 45_000, 4_000)}
    assert listener._client_seen == seen and listener.safety.last_seq == 8
    assert listener.stats["control_rx"] == 1 and not link.permits_motion()
    probe.visible.clear()
    listener._client_seen = time.monotonic() - 1
    listener.datagram_received(data, peer)
    assert not probe.visible


def test_matching_discards_wrong_frame_clock_uncertainty_and_duplicate():
    p = trial.PanelProbe()
    rx = 1_000_000
    p.sent(42, rx, rx + 12_000)
    p.changes.append((rx - 150_000, rx))
    for ack in [receipt(rx+1), receipt(rx, 43), receipt(rx, rtt=40_001),
                receipt(rx, elapsed=300_000), receipt(rx, elapsed=500)]:
        p.receive(ack, rx + 60_000)
    assert not p.visible and not p.first_panel.is_set() and p.rejected == 5
    p.receive(receipt(rx), rx + 60_000)
    p.receive(receipt(rx, elapsed=52_000), rx + 70_000)
    assert list(p.matches()) == [(150, 195, 2)]
    assert "median" not in " ".join(p.report())


def test_clock_jump_aborts_the_entire_run(monkeypatch):
    p = trial.PanelProbe()
    monkeypatch.setattr(trial.time, "monotonic_ns", lambda: 0)
    p.sent(42, 1_000_000, 1_012_000)
    with pytest.raises(RuntimeError, match="clock changed"):
        p.sent(43, 1_040_000, 1_052_000)


def test_recovery_requires_matching_hide_on_last_pre_pause_frame(monkeypatch):
    p = trial.PanelProbe()
    rx = 1_000_000
    now = rx + 12_000
    monkeypatch.setattr(trial.time, "monotonic_ns", lambda: now * 1000)
    p.sent(42, rx, rx + 12_000)
    p.receive(receipt(rx), rx + 60_000)
    p.interrupt(rx + 75_000)
    assert p.withhold(rx + 75_000)
    assert p.withhold(rx + 75_000 + trial.GAP_US - 1)
    resume = rx + 75_000 + trial.GAP_US
    now = resume
    assert not p.withhold(resume)
    p.sent(43, resume - 10_000, resume)
    p.receive(receipt(resume - 10_000, 43), resume + 50_000)
    assert p.recovery() is None
    p.receive(receipt(rx, 41, elapsed=212_000, hidden=True), rx + 225_000)
    assert p.recovery() is None
    p.receive(receipt(rx, elapsed=212_000, hidden=True), rx + 225_000)
    assert p.recovery() == (137, 35, 1098)


def test_same_picture_measurements_with_real_hevc_and_one_missing_receipt(monkeypatch):
    from benibridge.robot_link.resilient import PictureEncoder, ResilientPreview
    av = pytest.importorskip("av")
    encoder = PictureEncoder()
    panels = {}
    for left in (True, False):
        frame = av.VideoFrame(160, 120, "yuv420p")
        plane = frame.planes[0]
        plane.update(bytes(210 if (x < 80) == left else 50 for x in range(plane.line_size)) * plane.height)
        for uv in frame.planes[1:]:
            uv.update(bytes([128]) * uv.buffer_size)
        panels[left] = encoder.encode(frame, 0)
    link = trial.TimedPreview([])
    link.panel_probe = p = trial.PanelProbe()
    link.measurement = check_timing.Measurement()
    now = 0

    async def frames(self):
        nonlocal now
        for i in range(12):
            stamp = 1_000_000 + i * 1_650_000
            left = bool(i % 2)
            for dt in (-120_000, -70_000, -20_000, 130_000, 180_000):
                if dt == 130_000:
                    self.measurement.change(stamp, left)
                now = stamp + dt + 12_000
                yield replace(panels[left if dt > 0 else not left], bridge_rx_us=stamp + dt)

    async def exercise():
        number = 0
        async for packet in link.video_frames():
            rx = packet.bridge_rx_us
            p.sent(number, rx, now)
            if rx != 1_130_000:
                p.receive(receipt(rx, number), rx + 55_000)
            number += 1

    monkeypatch.setattr(ResilientPreview, "video_frames", frames)
    monkeypatch.setattr(server, "now_us", lambda: now)
    monkeypatch.setattr(trial.time, "monotonic_ns", lambda: now * 1000)
    asyncio.run(exercise())
    assert len(p.changes) == 12
    assert list(p.matches()) == [(130, 175, 2)] * 11
    assert "median=175.0 ms" in " ".join(p.report())
