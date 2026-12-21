"""Interactive FPV practice link. No owner credentials, robot socket or SDK."""
from __future__ import annotations

import asyncio
import math
import time

from .base import RobotLink
from .resilient import PictureEncoder, RATE
from .. import wire
from ..drive import standing_heartbeat


class PracticeRobot:
    """Illustrative chassis and camera. No measured actuator or braking model."""

    def __init__(self):
        self.x = self.z = self.heading = self.pan = self.tilt = 0.
        self.throttle = self.yaw = 0
        self._last_at = None
        self.word = standing_heartbeat(0, 0, pan_rate=0, pitch_channel=31)

    @property
    def view(self):
        return self.x, self.z, self.heading, self.pan, self.tilt

    def update(self, now: float, throttle: int, yaw: int, head_pan: int, head_tilt: int):
        dt = 0 if self._last_at is None else max(0., min(.04, now - self._last_at))
        self._last_at = now
        # Use only the previous tick's outputs for time already elapsed.
        turn = math.radians(180) * self.yaw / 1000 * dt
        distance = 4 * self.throttle / 1000 * dt
        midpoint = self.heading + turn / 2
        self.x = min(5., max(-5., self.x + distance * math.sin(midpoint)))
        self.z = min(5., max(-5., self.z + distance * math.cos(midpoint)))
        self.heading = math.remainder(self.heading + turn, math.tau)

        # These camera limits and signs are synthetic. A real pan controller
        # supplies a rate from feedback, never the headset's absolute target.
        target = math.radians(60) * head_pan / 1000
        change = math.radians(120) * dt
        self.pan += max(-change, min(change, target - self.pan))
        self.tilt = math.radians(30) * head_tilt / 1000
        rate = round(1000 * max(-1., min(1., (target - self.pan) / math.radians(10))))
        self.word = standing_heartbeat(throttle, yaw, pan_rate=rate,
                                       pitch_channel=31 + round(31 * head_tilt / 1000))
        # Read back the two actual packed drive channels so the rehearsal
        # also exercises the combined standing command.
        packed = int.from_bytes(self.word, "little")
        self.throttle = (packed & 2047) - 1000
        self.yaw = ((packed >> 11) & 2047) - 1000

    def stop(self):
        self.throttle = self.yaw = 0
        self._last_at = None
        self.word = standing_heartbeat(0, 0, pan_rate=0,
                                       pitch_channel=(int.from_bytes(self.word, "little") >> 33) & 63)


class DriveSimLink(RobotLink):
    def __init__(self):
        self.robot = PracticeRobot()
        self._ready = False

    async def connect(self):
        try:
            from ..drive_scene import render
            self._render = render
            self._encoder = PictureEncoder()
        except ImportError as error:
            raise RuntimeError("Drive practice needs the preview and calibration extras") from error
        self.robot = PracticeRobot()
        self._ready = True

    async def close(self):
        self.stop()
        self._ready = False

    def state(self):
        return wire.LINK_READY if self._ready else wire.LINK_DISCONNECTED

    def permits_motion(self):
        return True  # Commands only reach the in-memory model.

    def send_sticks(self, throttle, yaw, head_pan, head_tilt):
        if self._ready:
            self.robot.update(time.monotonic(), throttle, yaw, head_pan, head_tilt)

    def stop(self):
        self.robot.stop()

    def send_action(self, code):
        raise RuntimeError("Drive practice has no stunts")

    def _picture(self, view, sampled_us):
        pixels = self._render(*view)
        picture = self._encoder.av.VideoFrame.from_ndarray(pixels, format="bgr24")
        return self._encoder.encode(picture, sampled_us)

    async def video_frames(self):
        while self._ready:
            start = time.monotonic()
            picture = await asyncio.to_thread(self._picture, self.robot.view, time.time_ns() // 1000)
            if self._ready:
                yield picture
            await asyncio.sleep(max(0., start + 1 / RATE - time.monotonic()))
