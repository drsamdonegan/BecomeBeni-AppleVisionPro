"""Template for an additional robot adapter. The authorized SDK adapter lives in sdk.py.

For another supported link, use its installed library pinned to a known revision.

What to fill in:
  * connect(): pair or load credentials, open the session, start video.
  * send_sticks(): map -1000..1000 to the robot's channel units and limits.
    Head pan and tilt full scale must equal the robot's measured limits.
  * send_action(): map wire.ACTION_* to the robot's jump and flip commands.
  * video_frames(): yield one Annex-B access unit per frame, untouched.
  * request_keyframe(): only if the protocol supports it.

Register it in server.py `make_link()`.
"""
from __future__ import annotations

from typing import AsyncIterator

from .. import wire
from .base import RobotLink, VideoFrame


class TemplateRobotLink(RobotLink):
    def __init__(self, host: str) -> None:
        self._host = host
        self._state = wire.LINK_DISCONNECTED

    async def connect(self) -> None:
        raise NotImplementedError("Fill in after Phase 0. See the module docstring.")

    async def close(self) -> None:
        self._state = wire.LINK_DISCONNECTED

    def state(self) -> int:
        return self._state

    def send_sticks(self, throttle: int, yaw: int, head_pan: int, head_tilt: int) -> None:
        raise NotImplementedError

    def send_action(self, code: int) -> None:
        raise NotImplementedError

    async def video_frames(self) -> AsyncIterator[VideoFrame]:
        raise NotImplementedError
        yield  # pragma: no cover
