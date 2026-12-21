"""The one interface the bridge needs from whatever speaks Beni's protocol."""
from __future__ import annotations

import abc
from dataclasses import dataclass
from typing import AsyncIterator

from .. import wire


@dataclass(frozen=True)
class VideoFrame:
    data: bytes          # one H.265 access unit in Annex-B form
    keyframe: bool       # True if it contains an IRAP picture with parameter sets
    width: int = 0
    height: int = 0
    bridge_rx_us: int | None = None   # bridge wall clock when the SDK received this frame


class RobotLink(abc.ABC):
    """Axes are -1000..1000. Implementations convert to the robot's own units."""

    @abc.abstractmethod
    async def connect(self) -> None: ...

    @abc.abstractmethod
    async def close(self) -> None: ...

    @abc.abstractmethod
    def state(self) -> int:
        """Report connection, preview-only or drive-ready state using wire.LINK_*."""

    @abc.abstractmethod
    def send_sticks(self, throttle: int, yaw: int, head_pan: int, head_tilt: int) -> None:
        """Called at 50 Hz. Must not block."""

    @abc.abstractmethod
    def send_action(self, code: int) -> None:
        """Fire one action (wire.ACTION_*). Must not block."""

    @abc.abstractmethod
    def video_frames(self) -> AsyncIterator[VideoFrame]: ...

    def request_keyframe(self) -> None:
        """Ask the robot for an IDR frame if the protocol allows it."""

    def is_ready(self) -> bool:
        return self.state() == wire.LINK_READY

    def permits_motion(self) -> bool:
        """Explicit operator opt-in, independent of current telemetry or camera mode."""
        return False

    def stop(self) -> None:
        """Cancel drive and aim without moving the head to a new absolute target."""
        if self.permits_motion():
            raise NotImplementedError("Motion-capable adapters must implement stop()")

    def allows_action(self) -> bool:
        """Whether the link can currently accept a stunt request. Real adapters opt in."""
        return False

    def camera_mode(self) -> int:
        return wire.CAMERA_UNKNOWN

    def request_manual_camera(self) -> None:
        """Send an explicit operator request if the adapter supports switching."""
