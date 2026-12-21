"""A missing radio packet can cost one picture without invalidating its successors."""
import asyncio
import sys
import time

import pytest

from benibridge import h265, wire
from benibridge.robot_link.resilient import DigitalLook, PictureEncoder, ResilientPreview
from benibridge.safety import SafetyController
from benibridge.server import Bridge


def test_digital_crop_has_correct_direction_and_bounds():
    av = pytest.importorskip("av")
    crop = PictureEncoder()
    look = DigitalLook()
    frame = av.VideoFrame(100, 80, "yuv420p")
    luma = frame.planes[0]
    luma.update(bytes((x + 2 * y) % 256 for y in range(80) for x in range(luma.line_size)))
    for pan, tilt, expected in [(0, 0, 26), (250, 0, 36), (-1000, 0, 16),
                                 (0, 333, 10), (0, -1000, 42), (0, 0, 26)]:
        look.update(pan, tilt, 0.0)
        out = crop.crop(frame, look.offset(0.05))
        assert (out.width, out.height) == (80, 64)
        assert bytes(out.planes[0])[0] == expected


def test_only_fresh_selected_headset_can_pan_local_pixels():
    link = ResilientPreview([])
    assert link.look is None and not link.permits_motion() and not link.allows_action()
    link.look = DigitalLook()
    bridge = Bridge(link, SafetyController(), "192.168.7.2")
    packet = wire.Control(1, 20_000, head_pan=200, head_tilt=333).encode()
    bridge.datagram_received(packet, ("192.168.7.3", 1234))
    assert link.look.latest is None
    peer = ("192.168.7.2", 1234)
    bridge.datagram_received(packet, peer)
    assert link.look.offset(time.monotonic()) == (0.8, -1)
    assert link.look.offset(time.monotonic() + 0.2) == (0, 0)
    bridge.datagram_received(wire.Control(2, 40_000, flags=wire.FLAG_INHIBIT_HEAD,
                                          head_pan=200, head_tilt=333).encode(), peer)
    assert link.look.offset(time.monotonic()) == (0, 0)
    assert link.look.horizontal and link.look.vertical


def test_independent_frames_survive_repeated_gaps(clip):
    av = pytest.importorskip("av")
    encoder = PictureEncoder()
    source = av.CodecContext.create("hevc", "r")
    source.thread_count = 1
    reassembler = wire.Reassembler()
    delivered = []
    sent = 0
    for au, _ in h265.access_units(h265.split_nals(clip.read_bytes())):
        for frame in source.decode(av.Packet(au)):
            sent += 1
            encoded = encoder.encode(frame, 123456)
            assert (encoded.width, encoded.height) == (512, 384)
            assert encoded.keyframe and h265.is_keyframe(encoded.data)
            assert encoded.bridge_rx_us == 123456
            for index, fragment in enumerate(wire.fragment_frame(sent, encoded.data, True, 123456)):
                if not sent % 2 and index == 0:
                    continue
                full = reassembler.push(wire.VideoFragment.decode(fragment.encode()))
                if full:
                    # A completely new decoder on each recovery verifies independent restart.
                    receiver = av.CodecContext.create("hevc", "r")
                    receiver.thread_count = 1
                    picture, = receiver.decode(av.Packet(full[0]))
                    assert (picture.width, picture.height) == (512, 384)
                    delivered.append(sent)
        if sent >= 12:
            break
    assert delivered == [1, 3, 5, 7, 9, 11]


def test_rate_limited_camera_has_no_robot_input_and_discards_backlog(clip):
    pytest.importorskip("av")
    producer = """
import sys, time
from pathlib import Path
from benibridge import h265
assert not sys.stdin.buffer.read()
for au, _ in h265.access_units(h265.split_nals(Path(sys.argv[1]).read_bytes())):
    sys.stdout.buffer.write(len(au).to_bytes(4, 'big') + au)
    sys.stdout.buffer.flush()
    time.sleep(.013)
time.sleep(5)
"""
    link = ResilientPreview([sys.executable, "-c", producer, str(clip)])
    assert not link.permits_motion() and not link.allows_action()

    async def exercise():
        await link.connect()
        iterator = link.video_frames()
        try:
            async with asyncio.timeout(5):
                start = time.monotonic()
                pictures = [await anext(iterator) for _ in range(8)]
                assert time.monotonic() - start >= 0.20
                assert all(frame.keyframe for frame in pictures)
                assert pictures[-1].bridge_rx_us - pictures[0].bridge_rx_us > 130_000
        finally:
            await iterator.aclose()
            await link.close()
        assert link.state() == wire.LINK_DISCONNECTED
    asyncio.run(exercise())
