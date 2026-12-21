"""Offline monitor IPC. Only the isolated worker loads the video codecs."""
from importlib.util import find_spec
import json
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

from benibridge import h265, pan_video

pytestmark = pytest.mark.skipif(find_spec("av") is None, reason="install bridge[preview]")


@pytest.fixture
def video(monkeypatch):
    # Keep delivery ages independent of process startup and CI scheduling.
    now = [1000]
    monkeypatch.setattr(pan_video, "time", SimpleNamespace(
        monotonic_ns=lambda: round(now[0] * 1e9)))
    monitor = pan_video.PanVideo(SimpleNamespace(F_MORE=2))
    try:
        yield monitor, now
    finally:
        monitor.close()


@pytest.fixture
def pictures(clip):
    return [unit for unit, _ in h265.access_units(h265.split_nals(clip.read_bytes()))]


def drained(monitor):
    until = time.monotonic() + 4
    outputs = []
    while monitor._pending:
        assert time.monotonic() < until, "Monitor worker did not reply"
        frame = monitor.poll()
        if frame is not None:
            outputs.append(frame)
        time.sleep(.002)
    return outputs


def test_wait_for_restart_and_preserve_first_segment_timestamp(video, pictures):
    monitor, now = video
    monitor.receive(2, b"audio", 0)
    monitor.receive(1, b"unknown flags")
    monitor.receive(1, pictures[1], 0)
    assert not drained(monitor)
    assert monitor.summary()["decoded"] == 0
    monitor.receive(1, pictures[0][:256], 7, arrived=999.975)
    assert monitor.poll() is None
    monitor.receive(1, pictures[0][256:], 5, arrived=999.990)
    (stamp, jpeg), = drained(monitor)
    assert stamp == pytest.approx(999.975, abs=1e-7)
    assert jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9")
    assert len(jpeg) <= 24000
    # The JPEG must be usable on its own without any HEVC decoder state.
    reader = """
import av, json, sys
codec = av.CodecContext.create('mjpeg', 'r')
frame, = codec.decode(av.Packet(sys.stdin.buffer.read()))
print(json.dumps([frame.width, frame.height, frame.is_corrupt]))
"""
    result = subprocess.check_output([sys.executable, "-c", reader], input=jpeg)
    assert json.loads(result) == [384, 288, False]
    assert monitor.summary()["pictures"] == 2
    now[0] += .1
    assert monitor.poll() is None


def test_newest_only_no_duplicate_or_stale_refresh(video, pictures):
    monitor, now = video
    monitor.receive(1, pictures[0], 0)
    (first,) = drained(monitor)
    for i in range(1, 5):
        now[0] = 1000 + .01 * i
        monitor.receive(1, pictures[i], 0)
    assert not drained(monitor)
    now[0] = 1000.05
    stamp, frame = monitor.poll()
    assert stamp == pytest.approx(1000.04, abs=1e-7)
    assert frame != first[1]
    now[0] = 1000.1
    monitor.receive(1, pictures[5], 0, arrived=stamp)
    assert not drained(monitor)
    now[0] = 1001.
    monitor.receive(1, pictures[6], 0, arrived=1000.8)
    assert not drained(monitor)
    assert monitor.summary()["stale"] == 2
    assert monitor.summary()["offered"] == 2
    assert monitor.summary()["decoded"] == 7


def test_backlog_is_bounded_even_without_poll(video, pictures):
    monitor, _ = video
    for packet in pictures[:pan_video.MAX_PENDING]:
        monitor.receive(1, packet, 0)
    with pytest.raises(RuntimeError, match="backlog"):
        monitor.receive(1, pictures[pan_video.MAX_PENDING], 0)
    assert monitor.summary()["peak_pending"] == pan_video.MAX_PENDING
    monitor.close()
    monitor.close()
    assert monitor.poll() is None
    assert monitor._worker.poll() is not None


def test_partial_picture_cannot_overrun_input_limit(video, monkeypatch):
    monitor, _ = video
    monkeypatch.setattr(pan_video, "MAX_FRAME", 8)
    monitor.receive(1, b"123456", 2)
    with pytest.raises(RuntimeError, match="segment"):
        monitor.receive(1, b"789", 0)
    assert not monitor.summary()["pictures"]


def test_partial_socket_io_and_separate_parameter_sets(video, pictures, monkeypatch):
    monitor, now = video
    sock = monitor._sock

    class Partial:
        first = True

        def send(self, data):
            if self.first:
                self.first = False
                raise BlockingIOError
            return sock.send(data[:1024])

        def recv(self, n):
            return sock.recv(min(n, 500))

        def close(self):
            sock.close()

    monkeypatch.setattr(monitor, "_sock", Partial())
    for i in range(2):
        now[0] += .1
        payload = bytearray()
        for unit in h265.split_nals(pictures[0]):
            nal = b"\x00\x00\x00\x01" + unit
            if h265.nal_type(unit) in h265.PARAMETER_SET_TYPES:
                monitor.receive(1, nal, 0, arrived=now[0] - .025)
            else:
                payload.extend(nal)
        monitor.receive(1, payload, 0)
        (stamp, _), = drained(monitor)
        assert stamp == pytest.approx(now[0], abs=1e-7)
    assert monitor.summary()["decoded"] == 2


def test_unusable_keyframe_before_sync_does_not_offer_pixels(video, pictures):
    monitor, _ = video
    bogus = b"".join(b"\x00\x00\x01" + bytes((kind << 1, 1, 128)) for kind in (32, 33, 34, 19))
    monitor.receive(1, bogus, 0)
    assert not drained(monitor)
    monitor.receive(1, pictures[0], 0)
    assert drained(monitor)


def test_corrupt_input_after_first_picture_fails_closed(video, pictures):
    monitor, _ = video
    monitor.receive(1, pictures[0], 0)
    assert drained(monitor)
    monitor.receive(1, b"malformed", 0)
    with pytest.raises(RuntimeError, match="Monitor decoder"):
        drained(monitor)


def test_worker_exit_is_terminal_even_with_a_pending_picture(video, pictures):
    monitor, _ = video
    monitor.receive(1, pictures[0], 0)
    monitor._worker.kill()
    monitor._worker.wait(timeout=2)
    with pytest.raises(RuntimeError, match="decoder stopped"):
        monitor.poll()


def test_pilot_handoff_full_size_source(video, pictures):
    """A 1920 × 1440 source must fit the existing decoder and panel limits."""
    from fractions import Fraction
    import av
    if "libx265" not in av.codecs_available:
        pytest.skip("HEVC test encoder unavailable")
    monitor, now = video
    decoder = av.CodecContext.create("hevc", "r")
    encoder = av.CodecContext.create("libx265", "w")
    encoder.width, encoder.height, encoder.pix_fmt = 1920, 1440, "yuv420p"
    encoder.time_base = Fraction(1, 60)
    encoder.options = {"preset": "ultrafast", "tune": "zerolatency",
                       "x265-params": "log-level=error:repeat-headers=1:bframes=0:pools=2"}
    monitor.period_ns = pan_video.FAST_PERIOD_NS
    jpeg_decoder = av.CodecContext.create("mjpeg", "r")
    for index, unit in enumerate(pictures[:3]):
        original, = decoder.decode(av.Packet(unit))
        source = original.reformat(width=1920, height=1440, format="yuv420p")
        source.pict_type = av.video.frame.PictureType.NONE
        source.pts = index
        packet, = encoder.encode(source)
        payload = bytes(packet)
        now[0] += .04
        for offset in range(0, len(payload), 1200):
            flags = 7 if offset+1200 < len(payload) else 5
            monitor.receive(1, payload[offset:offset+1200], flags)
        (stamp, jpeg), = drained(monitor)
        assert stamp == pytest.approx(now[0])
        image, = jpeg_decoder.decode(av.Packet(jpeg))
        assert (image.width, image.height) == (384, 288)
    assert monitor.summary()["decoded"] == 3


def test_startup_burst_drains_before_code_and_limits_revert(video, pictures):
    from benibridge.folded_pan import CameraFirst
    monitor, now = video
    monitor.startup = True
    monitor.period_ns = pan_video.FAST_PERIOD_NS
    link = SimpleNamespace(ready=True, preview=SimpleNamespace(auth_at=now[0]),
                           warm_camera=lambda _: None, camera={"segments": 371})
    gate = CameraFirst(now[0])
    # The transport may release several held pictures within one callback.
    for unit in pictures[:36]:
        monitor.receive(1, unit, 5, arrived=now[0])
    assert len(monitor._pending) == 36
    assert monitor.summary()["worker_ready_ms"] >= 0
    now[0] += .2
    assert not drained(monitor)  # every opening picture is stale
    assert monitor.summary()["decoded"] == 36 and monitor._pending_bytes == 0
    assert not gate.poll(link, monitor, now[0])
    assert gate.shown is None and gate.count == 0
    for i in range(3):
        now[0] += .04
        monitor.receive(1, pictures[36+i], 5, arrived=now[0])
        deadline = time.monotonic()+3
        while monitor._pending:
            opened = gate.poll(link, monitor, now[0])
            assert time.monotonic() < deadline
            time.sleep(.001)
        assert opened == (i == 2)
        assert monitor.startup == (i < 2)
    assert gate.shown is not None and monitor.summary()["peak_pending"] == 36
    for packet in pictures[39:39+pan_video.MAX_PENDING]:
        monitor.receive(1, packet, 5)
    with pytest.raises(RuntimeError, match="backlog"):
        monitor.receive(1, pictures[51], 5)


def test_startup_byte_and_picture_budgets(video, monkeypatch):
    monitor, _ = video
    monitor.startup = True
    monkeypatch.setattr(pan_video, "STARTUP_BYTES", 6*pan_video.STARTUP_PENDING)
    for _ in range(pan_video.STARTUP_PENDING):
        monitor.receive(1, b"12", 5)
    with pytest.raises(RuntimeError, match="backlog"):
        monitor.receive(1, b"12", 5)


def test_startup_byte_limit_includes_pending_references(video, monkeypatch):
    monitor, _ = video
    monitor.startup = True
    monkeypatch.setattr(pan_video, "STARTUP_BYTES", 11)
    monitor.receive(1, b"12", 5)
    with pytest.raises(RuntimeError, match="startup byte limit"):
        monitor.receive(1, b"12", 5)


def test_passive_diagnostic_decodes_burst_without_presenting_backlog(video, pictures):
    # 219 ms of silence at 60 fps can release about 13 units together.
    monitor, now = video
    monitor.passive_bursts = True
    monitor.receive(1, pictures[0], 5)
    assert drained(monitor)
    now[0] += .2194
    for unit in pictures[1:15]:
        monitor.receive(1, unit, 5, arrived=now[0])
    assert not drained(monitor)
    # Even an in-flight frame with an old arrival timestamp is suppressed.
    now[0] += .01
    monitor.receive(1, pictures[15], 5, arrived=now[0]-.011)
    assert not drained(monitor)
    now[0] += .02
    monitor.receive(1, pictures[16], 5, arrived=now[0])
    (recovered,) = drained(monitor)
    assert recovered[0] == pytest.approx(now[0])
    stats = monitor.summary()
    assert stats["quarantined_bursts"] == stats["drained_bursts"] == 1
    assert stats["offered"] == 2 and stats["decoded"] == 17


@pytest.mark.parametrize("stage", ["draining", "drained", "fresh"])
def test_pairing_burst_requires_new_local_picture_before_begin(video, pictures, stage):
    monitor, now = video
    monitor.passive_bursts = True
    monitor.receive(1, pictures[0], 5)
    (initial,) = drained(monitor)
    source = initial[0]
    now[0] += .06
    for packet in pictures[1:18]:
        monitor.receive(1, packet, 5)
    assert monitor._draining
    if stage != "draining":
        assert not drained(monitor)
        assert not monitor._draining
    if stage == "fresh":
        now[0] += .02
        monitor.receive(1, pictures[18], 5)
        (new,) = drained(monitor)
        source = new[0]
    assert monitor.finish_code_wait(source) is (stage == "fresh")
    assert not monitor.passive_bursts
    if stage == "fresh":
        for packet in pictures[19:19+pan_video.MAX_PENDING]:
            monitor.receive(1, packet, 5)
        with pytest.raises(RuntimeError, match="backlog"):
            monitor.receive(1, pictures[31], 5)


def test_normal_preflight_queue_does_not_block_begin(video, pictures):
    monitor, _ = video
    monitor.passive_bursts = True
    monitor.receive(1, pictures[0], 5)
    (initial,) = drained(monitor)
    for packet in pictures[1:1+pan_video.MAX_PENDING]:
        monitor.receive(1, packet, 5)
    assert monitor.finish_code_wait(initial[0])
    assert not monitor.passive_bursts
    with pytest.raises(RuntimeError, match="backlog"):
        monitor.receive(1, pictures[13], 5)


def test_passive_diagnostic_keeps_hard_caps(video, pictures):
    monitor, _ = video
    monitor.passive_bursts = True
    for unit in pictures[:pan_video.PASSIVE_PENDING]:
        monitor.receive(1, unit, 5)
    with pytest.raises(RuntimeError, match="backlog"):
        monitor.receive(1, pictures[pan_video.PASSIVE_PENDING], 5)


def test_passive_diagnostic_byte_cap(video, monkeypatch):
    monitor, _ = video
    monitor.passive_bursts = True
    monkeypatch.setattr(pan_video, "STARTUP_BYTES", 11)
    monitor.receive(1, b"12", 5)
    with pytest.raises(RuntimeError, match="burst byte limit"):
        monitor.receive(1, b"12", 5)
