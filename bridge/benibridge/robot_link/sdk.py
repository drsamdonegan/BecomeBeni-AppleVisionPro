"""Local process adapter for the authenticated Mondo SDK client in bridge/sdk-client."""
from __future__ import annotations

import asyncio
import contextlib
import json
import math
import os
import struct
import time
from collections.abc import AsyncIterator
from pathlib import Path

from .. import h265, wire
from .base import RobotLink, VideoFrame
from .resilient import independent_frames


class SDKRobotLink(RobotLink):
    def __init__(self, client: str, credentials: Path, motion: bool, actions: bool,
                 pan_limit_deg: float, pan_zero_deg: float, tilt_scale: float = 0,
                 verbose: bool = False, pitch_range_deg: list[float] | None = None,
                 start_pitch_channel: int | None = None, *, aim_only: bool = False,
                 independent_video: bool = False) -> None:
        self._independent_video = independent_video
        if aim_only and (motion or actions):
            raise ValueError("--sdk-aim-only excludes driving and actions")
        if aim_only and not (pan_limit_deg or tilt_scale):
            raise ValueError("--sdk-aim-only requires a calibrated pan or tilt axis")
        if (motion or aim_only) and start_pitch_channel is None and pitch_range_deg is None:
            raise ValueError("Motion needs --sdk-start-pitch-channel or calibrated --sdk-pitch-range-deg")
        self._can_handoff = pitch_range_deg is not None
        self._aim_only = aim_only
        motion = motion or aim_only
        if actions and not motion:
            raise ValueError("--sdk-actions requires --sdk-motion")
        if not -180 <= pan_limit_deg <= 180 or not -180 <= pan_zero_deg <= 180:
            raise ValueError("Pan limits and centre must be finite degrees between -180 and 180")
        if not -1 <= tilt_scale <= 1:
            raise ValueError("--sdk-tilt-scale must be between -1 and 1")
        self._argv = [client, os.fspath(credentials), str(int(motion)), str(int(actions)),
                      str(pan_limit_deg), str(pan_zero_deg), str(tilt_scale)]
        # Older helpers reject unknown options before opening any robot session.
        if motion:
            self._argv.append("--require-stop-v1")
        if aim_only:
            self._argv.extend(["--aim-only", "--require-aim-feedback-v1"])
        elif motion:
            self._argv.append("--require-drive-feedback-v1")
        if verbose:
            self._argv.append("--diagnostics")
        if pitch_range_deg is not None:
            if (len(pitch_range_deg) != 2 or not all(math.isfinite(x) for x in pitch_range_deg)
                    or pitch_range_deg[0] == pitch_range_deg[1]):
                raise ValueError("--sdk-pitch-range-deg needs two distinct finite angles")
            self._argv += ["--pitch-range-deg", *map(str, pitch_range_deg)]
        if start_pitch_channel is not None:
            if not 0 <= start_pitch_channel <= 62:
                raise ValueError("--sdk-start-pitch-channel must be in 0..62")
            self._argv += ["--start-pitch-channel", str(start_pitch_channel)]
        self._proc: asyncio.subprocess.Process | None = None
        self._reader: asyncio.Task | None = None
        self._connected = asyncio.Event()
        self._frames: asyncio.Queue[VideoFrame | None] = asyncio.Queue(maxsize=4)
        self._status_at = 0.0
        self._ready = False
        self._actions = False
        self._camera_mode = wire.CAMERA_UNKNOWN
        self._last_axes: tuple[list[int], float] | None = None
        self._needs_stop = False
        self._need_key = True
        self._headers = h265.StreamHeaders()
        self._motion = motion
        self._actions_enabled = actions

    async def connect(self) -> None:
        if self._proc is not None:
            raise RuntimeError("SDK helper already started")
        if not Path(self._argv[1]).is_file():
            raise FileNotFoundError("Provide a locally exported, authorized Mondo SDK credentials file")
        self._proc = await asyncio.create_subprocess_exec(
            *self._argv, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
            env={**os.environ, "BENI_FPV_CAMERA_MODE_STATUS": "1"})
        self._reader = asyncio.create_task(self._read())
        try:
            async with asyncio.timeout(80):
                await self._connected.wait()
            if self._reader.done():
                self._reader.result()
        except BaseException:
            await self.close()
            raise

    async def _read(self) -> None:
        assert self._proc and self._proc.stdout
        stream = self._proc.stdout
        try:
            while True:
                kind, length = struct.unpack(">cI", await stream.readexactly(5))
                if length > 4 * 1024 * 1024:
                    raise RuntimeError("Oversized SDK helper record")
                data = await stream.readexactly(length)
                if kind == b"S" and len(data) in (2, 3):
                    self._ready, self._actions = map(bool, data[:2])
                    self._camera_mode = data[2] if len(data) == 3 else wire.CAMERA_UNKNOWN
                    self._status_at = time.monotonic()
                    if not self.is_ready():
                        self._last_axes = None
                    self._connected.set()
                elif kind == b"D" and not data:
                    self._clear_frames()
                    self._headers.clear()
                    self._need_key = True
                    self.request_keyframe()
                elif kind == b"V" and len(data) > 8:
                    recv_ms = int.from_bytes(data[:8], "big")
                    age = time.time_ns() // 1_000_000 - recv_ms
                    data = data[8:]
                    if self._frames.full() or not 0 <= age <= 160:
                        self._clear_frames()
                        self._need_key = True
                        self.request_keyframe()
                        if not 0 <= age <= 160:
                            continue
                    data, key = self._with_parameter_sets(data)
                    if not data:
                        continue
                    if key:
                        self._need_key = False
                    if not self._need_key:
                        self._frames.put_nowait(VideoFrame(data, key, bridge_rx_us=recv_ms * 1000))
                else:
                    raise RuntimeError("Invalid SDK helper record")
        except asyncio.IncompleteReadError as error:
            raise RuntimeError("SDK client exited; check tester access, credentials, and single-client ownership") from error
        finally:
            self._ready = self._actions = False
            self._connected.set()
            self._clear_frames()
            self._frames.put_nowait(None)

    def _clear_frames(self) -> None:
        while not self._frames.empty():
            self._frames.get_nowait()

    def _with_parameter_sets(self, data: bytes) -> tuple[bytes, bool]:
        return self._headers.receive(data)

    def state(self) -> int:
        if self._proc is None or self._reader is None or self._reader.done():
            return wire.LINK_DISCONNECTED
        if time.monotonic() - self._status_at <= 0.25:
            if not self._motion:
                return wire.LINK_PREVIEW
            if self._ready:
                return wire.LINK_AIM_ONLY if self._aim_only else wire.LINK_READY
        return wire.LINK_CONNECTING

    def is_ready(self) -> bool:
        return self.state() in (wire.LINK_READY, wire.LINK_AIM_ONLY)

    def permits_motion(self) -> bool:
        return self._motion

    def stop(self) -> None:
        # Sending ordinary zero axes would steer the gimbal and recenter pitch.
        # Losing telemetry invalidates the cached sample but does not acknowledge a stop.
        self._last_axes = None
        if self._motion and self._needs_stop and self._write({"kind": "stop"}):
            self._needs_stop = False

    def allows_action(self) -> bool:
        return self._actions_enabled and not self._aim_only and self.is_ready() and self._actions

    def camera_mode(self) -> int:
        if self.state() != wire.LINK_DISCONNECTED and time.monotonic() - self._status_at <= 0.25:
            if not self._can_handoff and self._camera_mode in (wire.CAMERA_SWITCH_AVAILABLE, wire.CAMERA_SWITCH_FAILED):
                return wire.CAMERA_UNKNOWN
            return self._camera_mode
        return wire.CAMERA_UNKNOWN

    def request_manual_camera(self) -> None:
        if self._motion and self.camera_mode() in (wire.CAMERA_SWITCH_AVAILABLE, wire.CAMERA_SWITCH_FAILED):
            if self._write({"kind": "manualcamera", "sent_ms": time.time_ns() // 1_000_000}):
                self._camera_mode = wire.CAMERA_SWITCH_PENDING
                self._ready = self._actions = False
                self._last_axes = None

    def send_action(self, code: int) -> None:
        sample = self._last_axes
        if (not self.allows_action() or code not in wire.VALID_ACTIONS or sample is None
                or time.monotonic() - sample[1] > 0.08 or any(abs(v) > 100 for v in sample[0][:2])):
            raise RuntimeError("No current, stationary SDK control sample")
        body = {"kind": "sticks", "sent_ms": time.time_ns() // 1_000_000,
                "axes": [0, 0, *sample[0][2:]], "action": code}
        if not self._write(body):
            raise RuntimeError("SDK client unavailable to accept the action")

    def _write(self, body: dict) -> bool:
        stream = self._proc.stdin if self._proc else None
        if stream and not stream.is_closing() and stream.transport.get_write_buffer_size() == 0:
            stream.write(json.dumps(body, separators=(",", ":")).encode("ascii") + b"\n")
            return True
        return False

    def send_sticks(self, throttle: int, yaw: int, head_pan: int, head_tilt: int) -> None:
        if self._motion and self.is_ready():
            if self._needs_stop and self._last_axes is None:
                # Retry a blocked stop before any new intent. Rust also expires old sticks.
                self.stop()
                return
            axes = [0, 0, head_pan, head_tilt] if self._aim_only else [throttle, yaw, head_pan, head_tilt]
            self._needs_stop = True
            if self._write({"kind": "sticks", "sent_ms": time.time_ns() // 1_000_000,
                            "axes": axes, "action": 0}):
                self._last_axes = (axes, time.monotonic())

    def request_keyframe(self) -> None:
        self._write({"kind": "keyframe"})

    def video_frames(self) -> AsyncIterator[VideoFrame]:
        source = self._camera_frames()
        return independent_frames(source) if self._independent_video else source

    async def _camera_frames(self) -> AsyncIterator[VideoFrame]:
        while (frame := await self._frames.get()) is not None:
            yield frame
        if self._reader:
            await self._reader

    async def close(self) -> None:
        proc, reader = self._proc, self._reader
        if self._motion and self._needs_stop:
            with contextlib.suppress(OSError, RuntimeError):
                self.stop()
        self._ready = self._actions = False
        if proc:
            if proc.stdin:
                proc.stdin.close()  # EOF makes the SDK client issue a neutral frame and release its session.
            try:
                await asyncio.wait_for(proc.wait(), 2)
            except asyncio.TimeoutError:
                with contextlib.suppress(ProcessLookupError):
                    proc.kill()
                await proc.wait()
        if reader:
            reader.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await reader
        self._reader = self._proc = None
        self._needs_stop = False
        self._need_key = True
        self._headers.clear()
        self._connected.clear()
        self._clear_frames()
