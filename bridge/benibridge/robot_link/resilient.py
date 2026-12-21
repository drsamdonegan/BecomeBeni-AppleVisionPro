"""Loss-tolerant paired preview for the existing headset's single-frame receiver."""
from __future__ import annotations

import asyncio
import contextlib
from fractions import Fraction
import time

from .. import h265
from .base import VideoFrame
from .preview import PreviewLink

RATE = 24
MAX_AGE_US = 180_000


class DigitalLook:
    """1.25× digital window, using only the existing headset's normalised aim axes."""

    def __init__(self):
        self.latest = None
        self.horizontal = self.vertical = False

    def update(self, pan, tilt, now):
        self.latest = (pan, tilt, now)
        self.horizontal |= abs(pan) >= 60
        self.vertical |= abs(tilt) >= 60

    def offset(self, now):
        if self.latest is None or now - self.latest[2] >= 0.18:
            return (0.0, 0.0)
        pan, tilt, _ = self.latest
        # v1 defaults to 60° and 30° full scale. The app applies its deadband.
        # Video pixel rows grow downwards while the app sends positive tilt up.
        return max(-1, min(1, pan / 250)), max(-1, min(1, -tilt / 333))


class PictureEncoder:
    """Every packet produced by the encoder must be a standalone HEVC access unit."""

    def __init__(self):
        import av
        self.av = av
        self.encoder = None
        self.pts = 0
        self.crop_graph = None
        self.crop_format = None

    def crop(self, source, offset):
        width, height = source.width, source.height
        key = (width, height, source.format.name)
        cw, ch = width * 4 // 5 & ~1, height * 4 // 5 & ~1
        if self.crop_format != key:
            graph = self.av.filter.Graph()
            inlet = graph.add_buffer(width=width, height=height, format=source.format.name,
                                     time_base=Fraction(1, RATE))
            crop = graph.add("crop", f"{cw}:{ch}:0:0")
            outlet = graph.add("buffersink")
            inlet.link_to(crop)
            crop.link_to(outlet)
            graph.configure()
            self.crop_graph = graph, inlet, crop, outlet
            self.crop_format = key
        _, inlet, crop, outlet = self.crop_graph
        x = round((offset[0] + 1) * (width - cw) / 4) * 2
        y = round((offset[1] + 1) * (height - ch) / 4) * 2
        crop.process_command("x", str(x))
        crop.process_command("y", str(y))
        inlet.push(source)
        return outlet.pull()

    def encode(self, source, received_us: int, offset=None) -> VideoFrame:
        if offset is not None:
            source = self.crop(source, offset)
        if self.encoder is None:
            scale = min(1, 512 / source.width, 384 / source.height)
            enc = self.av.CodecContext.create("libx265", "w")
            enc.width = max(16, int(source.width * scale) & ~1)
            enc.height = max(16, int(source.height * scale) & ~1)
            enc.pix_fmt = "yuv420p"
            enc.time_base = Fraction(1, RATE)
            enc.framerate = Fraction(RATE, 1)
            enc.gop_size = 1
            enc.max_b_frames = 0
            enc.bit_rate = 1_300_000
            enc.options = {
                "preset": "ultrafast", "tune": "zerolatency",
                "x265-params": "keyint=1:repeat-headers=1:annexb=1:bframes=0:info=0:"
                               "pools=none:frame-threads=1:log-level=error:vbv-maxrate=1450:vbv-bufsize=160",
            }
            enc.open()
            self.encoder = enc
        enc = self.encoder
        picture = source.reformat(width=enc.width, height=enc.height, format=enc.pix_fmt)
        picture.time_base = enc.time_base
        picture.pts = self.pts
        self.pts += 1
        picture.pict_type = self.av.video.frame.PictureType.I
        packets = enc.encode(picture)
        if len(packets) != 1 or not h265.is_keyframe(data := bytes(packets[0])):
            raise RuntimeError("Expected an immediately decodable HEVC picture")
        return VideoFrame(data, True, enc.width, enc.height, received_us)


class ResilientPreview(PreviewLink):
    """Decode all camera references, encode only the latest picture at each display tick."""

    look: DigitalLook | None = None
    panel_probe = None  # Optional, in-process observer for the stationary timing trial.

    def video_frames(self):
        return independent_frames(super().video_frames(), self.look)


async def independent_frames(source, look: DigitalLook | None = None):
    """Consume complete incoming HEVC frames and retain their original receive times."""
    import av

    decoder = av.CodecContext.create("hevc", "r")
    decoder.thread_count = 1
    encoder = PictureEncoder()
    latest = asyncio.Queue(maxsize=1)

    async def read():
        try:
            async for unit in source:
                frames = await asyncio.to_thread(decoder.decode, av.Packet(unit.data))
                for frame in frames:
                    if latest.full():
                        latest.get_nowait()
                    latest.put_nowait((frame, unit.bridge_rx_us))
        finally:
            if latest.full():
                latest.get_nowait()
            latest.put_nowait(None)

    task = asyncio.create_task(read())
    next_frame = 0.0
    try:
        while True:
            await asyncio.sleep(max(0.0, next_frame - time.monotonic()))
            item = await latest.get()
            if item is None:
                await task
                return
            frame, rx = item
            if rx is None or time.time_ns() // 1000 - rx >= MAX_AGE_US:
                continue
            offset = look.offset(time.monotonic()) if look else None
            output = await asyncio.to_thread(encoder.encode, frame, rx, offset)
            if time.time_ns() // 1000 - rx >= MAX_AGE_US:
                continue
            # Never catch up with a burst after decoding or network stalls.
            next_frame = max(next_frame + 1 / RATE, time.monotonic() + 0.75 / RATE)
            yield output
    finally:
        task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await task
