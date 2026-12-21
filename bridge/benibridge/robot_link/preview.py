"""Camera-only input. The producer gets no path back from the control socket."""
from __future__ import annotations

import asyncio
import contextlib
import logging
from pathlib import Path
import sys
import time
from typing import AsyncIterator

from .base import RobotLink, VideoFrame
from .. import h265, wire

log = logging.getLogger("benibridge")
CAPTURE = Path(__file__).resolve().parents[2] / "capture/.build/release/beni-capture"
MAX_FRAME = 4_000_000


class PreviewLink(RobotLink):
    def __init__(self, command: list[str]) -> None:
        self._command = command
        self._process: asyncio.subprocess.Process | None = None
        self._last_picture: float | None = None

    @classmethod
    def capture(cls, device_id: str) -> PreviewLink:
        if not CAPTURE.is_file():
            raise ValueError("Build beni-capture with swift build -c release --package-path bridge/capture")
        if not device_id.strip() or device_id.startswith("-"):
            raise ValueError("Choose a device ID from beni-capture --list")
        return cls([str(CAPTURE), "--device", device_id])

    @classmethod
    def paired(cls, address: str, pair_file: Path, *, request_video: bool = False) -> PreviewLink:
        # The authenticated viewer has its own process and no headset input.
        cmd = [sys.executable, "-m", "benibridge.paired", address, str(pair_file)]
        if request_video:
            cmd.append("--request-video")
        return cls(cmd)

    @classmethod
    def gateway(cls, port: int) -> PreviewLink:
        if not 1 <= port <= 65535:
            raise ValueError("Invalid local gateway port")
        return cls([sys.executable, "-m", "benibridge.gateway", str(port)])

    async def connect(self) -> None:
        if self._process is not None:
            raise RuntimeError("Preview already open")
        self._process = await asyncio.create_subprocess_exec(
            *self._command, stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE)

    def state(self) -> int:
        if self._process is None or self._process.returncode is not None:
            return wire.LINK_DISCONNECTED
        if self._last_picture is None or time.monotonic() - self._last_picture > 0.25:
            return wire.LINK_CONNECTING
        return wire.LINK_PREVIEW

    def send_sticks(self, throttle: int, yaw: int, head_pan: int, head_tilt: int) -> None:
        raise RuntimeError("No controls on a video-only link")

    def send_action(self, code: int) -> None:
        raise RuntimeError("No actions on a video-only link")

    async def video_frames(self) -> AsyncIterator[VideoFrame]:
        if not self._process or not self._process.stdout:
            raise RuntimeError("Preview is not open")
        stream = self._process.stdout
        headers = h265.StreamHeaders()
        need_key = True
        last_key = time.monotonic()
        while True:
            try:
                async with asyncio.timeout(20 if self._last_picture is None else 5):
                    length = int.from_bytes(await stream.readexactly(4), "big")
                    if not 0 < length <= MAX_FRAME:
                        raise RuntimeError(f"Invalid video size ({length} bytes)")
                    data = await stream.readexactly(length)
            except asyncio.IncompleteReadError as exc:
                raise RuntimeError("Camera source closed. Check the selected input and restart preview.") from exc
            except TimeoutError as exc:
                raise RuntimeError("Camera source stalled. Check the source and restart preview.") from exc
            rx_us = time.time_ns() // 1000
            now = time.monotonic()
            if self._last_picture is not None and now - self._last_picture > 0.25:
                need_key = True
                headers.clear()
                self._last_picture = None
            if not data.startswith((b"\x00\x00\x01", b"\x00\x00\x00\x01")):
                raise RuntimeError("Expected Annex-B HEVC video")
            data, key = headers.receive(data)
            if len(data) > MAX_FRAME:
                raise RuntimeError("Oversized HEVC picture with decoder headers")
            if key:
                last_key = now
                if need_key:
                    log.info("HEVC preview synchronised. Motion disabled.")
                need_key = False
            if now - last_key > 10:
                raise RuntimeError("No self-contained HEVC keyframe for 10 seconds")
            if need_key or not data:
                continue
            self._last_picture = now
            yield VideoFrame(data, key, bridge_rx_us=rx_us)

    async def close(self) -> None:
        proc, self._process = self._process, None
        self._last_picture = None
        if proc is None:
            return
        if proc.returncode is None:
            with contextlib.suppress(ProcessLookupError):
                proc.terminate()
        try:
            await asyncio.wait_for(proc.communicate(), 1)
        except TimeoutError:
            with contextlib.suppress(ProcessLookupError):
                proc.kill()
            await proc.communicate()


async def check_preview(link: RobotLink, samples: int = 30) -> None:
    """Decode a video sample locally without opening a bridge port or recording it."""
    try:
        import av
    except ImportError as exc:
        raise RuntimeError("Local preview checks require pip install -e 'bridge[preview]'") from exc
    decoder = av.CodecContext.create("hevc", "r")
    decoder.thread_count = 1
    decoded = keys = 0
    visible = False
    started = time.monotonic()
    try:
        await link.connect()
        async with asyncio.timeout(30):
            async for picture in link.video_frames():
                keys += int(picture.keyframe)
                for frame in decoder.decode(av.Packet(picture.data)):
                    decoded += 1
                    if decoded == 1:
                        print(f"First picture decoded at {frame.width}x{frame.height}.", flush=True)
                    if not visible:
                        # Small greyscale sample stays in memory. A black app surface
                        # can be valid HEVC, even when capture is unavailable.
                        plane = frame.reformat(width=64, height=36, format="gray").planes[0]
                        pixels = memoryview(plane)
                        visible = any(max(pixels[y * plane.line_size:y * plane.line_size + 64]) > 12
                                      for y in range(36))
                    if decoded == samples:
                        if not visible:
                            raise RuntimeError("The decoded sample looks black. Check Pilot and the selected input.")
                        print(f"Decoded {decoded} frames at {frame.width}x{frame.height}, "
                              f"{keys} keyframes in {time.monotonic() - started:.2f}s including startup. "
                              "Local check only. No headset or motion.")
                        return
        raise RuntimeError("Preview ended before validation completed")
    finally:
        await link.close()
