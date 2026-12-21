"""A fake Beni: replays an H.265 clip in a loop and records every command."""
from __future__ import annotations

import asyncio
import bisect
import logging
import time
from pathlib import Path
from typing import AsyncIterator

from .. import h265, wire
from .base import RobotLink, VideoFrame

log = logging.getLogger(__name__)


class MockRobotLink(RobotLink):
    def __init__(self, clip: str | Path, fps: float = 30.0, width: int = 0, height: int = 0,
                 *, start_outside_manual: bool = False) -> None:
        self._clip = Path(clip)
        self._fps = fps
        self._size = (width, height)
        self._state = wire.LINK_DISCONNECTED
        self._start_outside_manual = start_outside_manual
        self._frames: list[tuple[bytes, bool]] = []
        self._keyframes: list[int] = []
        self._seek_keyframe = False
        self._next_key_request_at = 0.0
        self.stick_log: list[tuple[float, int, int, int, int]] = []
        self._last_reported_axes: tuple[int, int, int, int] | None = None
        self._last_report_at = 0.0
        self.action_log: list[tuple[float, int]] = []
        self.keyframe_requests = 0

    async def connect(self) -> None:
        self._state = wire.LINK_CONNECTING
        data = await asyncio.to_thread(self._clip.read_bytes)
        self._frames = list(h265.access_units(h265.split_nals(data)))
        if not self._frames or not self._frames[0][1]:
            raise RuntimeError(f"{self._clip} must start with an IRAP frame carrying VPS, SPS and PPS")
        self._keyframes = [i for i, (_, key) in enumerate(self._frames) if key]
        self._seek_keyframe = False
        self._next_key_request_at = 0.0
        self._state = wire.LINK_PREVIEW if self._start_outside_manual else wire.LINK_READY

    async def close(self) -> None:
        self._state = wire.LINK_DISCONNECTED

    def state(self) -> int:
        return self._state

    def permits_motion(self) -> bool:
        return True

    def stop(self) -> None:
        self.send_sticks(0, 0, 0, 0)

    def camera_mode(self) -> int:
        if self._state == wire.LINK_PREVIEW:
            return wire.CAMERA_SWITCH_AVAILABLE
        return wire.CAMERA_MANUAL if self.is_ready() else wire.CAMERA_UNKNOWN

    def request_manual_camera(self) -> None:
        if self._state == wire.LINK_PREVIEW:
            self._state = wire.LINK_READY

    def send_sticks(self, throttle: int, yaw: int, head_pan: int, head_tilt: int) -> None:
        now = time.monotonic()
        axes = (throttle, yaw, head_pan, head_tilt)
        self.stick_log.append((now, *axes))
        if len(self.stick_log) > 5000:
            del self.stick_log[:2500]
        if log.isEnabledFor(logging.DEBUG) and axes != self._last_reported_axes:
            last = self._last_reported_axes
            drive_changed = last is None or any(last[:2]) != any(axes[:2])
            if drive_changed or now - self._last_report_at >= 0.25:
                log.debug("mock output: throttle=%d yaw=%d head_pan=%d head_tilt=%d", *axes)
                self._last_reported_axes = axes
                self._last_report_at = now

    def send_action(self, code: int) -> None:
        self.action_log.append((time.monotonic(), code))

    def allows_action(self) -> bool:
        return self.is_ready()

    def request_keyframe(self) -> None:
        self.keyframe_requests += 1
        now = time.monotonic()
        if now >= self._next_key_request_at:
            self._seek_keyframe = True
            self._next_key_request_at = now + 0.2

    async def video_frames(self) -> AsyncIterator[VideoFrame]:
        period = 1.0 / self._fps
        next_t = time.monotonic()
        index = 0
        while self._state in (wire.LINK_READY, wire.LINK_PREVIEW):
            if self._seek_keyframe:
                self._seek_keyframe = False
                pos = bisect.bisect_left(self._keyframes, index)
                index = self._keyframes[pos % len(self._keyframes)]
            data, key = self._frames[index]
            index = (index + 1) % len(self._frames)
            yield VideoFrame(data, key, *self._size, bridge_rx_us=time.time_ns() // 1000)
            next_t += period
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))
            next_t = max(next_t, time.monotonic() - period)
