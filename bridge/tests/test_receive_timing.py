import json
import socket
import struct
import time
from threading import Event
from types import SimpleNamespace

from benibridge.feedback import MODE, ROBOT
from benibridge.receive_timing import ArrivalClock, DecodeQueue, ReceiveTiming


def test_arrival_clock_is_local_and_missing_metadata_stays_unknown():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        sock.settimeout(1)
        clock = ArrivalClock(sock)
        before = time.monotonic_ns()
        sock.sendto(b"synthetic", sock.getsockname())
        data, arrived, read = clock.receive(sock)
        assert data == b"synthetic" and read >= before
        if arrived is not None:
            assert before <= arrived <= read
        clock.scale = None
        sock.sendto(b"fallback", sock.getsockname())
        assert clock.receive(sock)[:2] == (b"fallback", None)


def test_arrival_units_and_rejection_of_untrusted_clock(monkeypatch):
    clock = ArrivalClock.__new__(ArrivalClock)
    clock.scale = (125, 3)
    now = 10_000_000_000
    monkeypatch.setattr(time, "monotonic_ns", lambda: now)
    def read(raw, flags=0):
        meta = [(socket.SOL_SOCKET, 4, struct.pack("=Q", raw))]
        sock = SimpleNamespace(recvmsg=lambda *_: (b"test", meta, flags, None))
        return clock.receive(sock)[1]
    assert read(239_976_000) == now-1_000_000
    assert read(240_000_003) is None
    assert read(1) is None
    assert read(239_976_000, socket.MSG_CTRUNC) is None


def test_packet_timing_separates_socket_delay_from_arrival_gap_and_held_segments():
    trace = ReceiveTiming()
    trace.packet(1_000_000, 1_020_000, 1_090_000, 1, 0)
    trace.packet(2_000_000, 5_000_000, 5_110_000, 1, 3)
    trace.packet(161_000_000, 161_040_000, 161_090_000, 4, 0)
    trace.packet(None, 163_000_000, 163_040_000, 5, 0)
    trace.packet(165_000_000, 166_000_000, 166_060_000, 6, 0)
    report = trace.report()
    assert report["releases"][1] == [2, 4, 2, 2, 156040, 159000, 3000, 110, 3]
    assert report["releases"][2][5:7] == [None, None]
    assert report["releases"][3][5] is None
    json.dumps(report, allow_nan=False)


def test_receiver_reads_ahead_without_refreshing_or_reordering_waiting_pictures():
    seen = []
    started, unblock = Event(), Event()
    live = SimpleNamespace(failure=None, stopped=lambda: False,
                           observe=lambda topic, _, t: seen.append((topic, t)))
    sink = SimpleNamespace(input_index=0)
    def decode(packet, stamp):
        sink.input_index += 1
        seen.append((packet, stamp))
        if packet == b"first":
            started.set()
            assert unblock.wait(1.)
    sink.decode = decode
    with DecodeQueue(sink, live) as receiver:
        receiver.write(b"first")
        receiver.flush()
        assert started.wait(1.)
        receiver.observe(ROBOT, b"body", time.monotonic())
        receiver.observe("irrelevant", b"ignored", time.monotonic())
        receiver.write(b"sec")
        receiver.write(b"ond")
        receiver.flush()
        receiver.observe(MODE, b"mode", time.monotonic())
        release = time.monotonic()
        unblock.set()
    assert not live.failure and not receiver.thread.is_alive()
    assert [s[0] for s in seen] == [b"first", ROBOT, b"second", MODE]
    assert all(a[1] <= b[1] <= release for a, b in zip(seen, seen[1:]))
    assert set(receiver.wait_us) == {1, 2}


def test_receiver_overflow_stops_instead_of_dropping_a_compressed_picture():
    live = SimpleNamespace(failure=None, stopped=lambda: False)
    queue = DecodeQueue(None, live)
    for i in range(33):
        queue.write(b"test")
        queue.flush()
    assert queue.high_water == 32 and live.failure == "Camera decode backlog"
    queue.close()


def test_receiver_latches_decoder_failure():
    def fail(*_):
        raise ValueError("private contents")
    live = SimpleNamespace(failure=None, stopped=lambda: False)
    with DecodeQueue(SimpleNamespace(input_index=0, decode=fail), live) as receiver:
        receiver.write(b"x")
        receiver.flush()
    assert live.failure == "Camera queue failed. ValueError"
