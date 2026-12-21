"""Chassis controls shared by practice and the bridge. No device or transport."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class _Axis:
    value: int = 0
    direction: int = 0
    stopped_at: float = 0.0

    def advance(self, target: int, now: float, step: int) -> int:
        # Never slew through a stop. Reductions are immediate. An opposite
        # request must first spend 100 ms at neutral, even across a release.
        direction = (target > 0) - (target < 0)
        if self.value and direction != self.direction:
            self.value = 0
            self.stopped_at = now
        if direction and (not self.direction or direction == self.direction
                          or now - self.stopped_at >= .100):
            self.value = direction * min(abs(target), abs(self.value) + step)
            if self.value:
                self.direction = direction
        return self.value


class DriveRamp:
    """Apply AFTER the bridge caps. One rise per fresh input and output tick.

    At 50 Hz, the default 300/600 limits take ten steps. Duplicate ticks,
    backlogged arrivals and long stalls cannot accumulate acceleration credit.
    """

    def __init__(self):
        self.forward = _Axis()
        self.turn = _Axis()
        self._last_tick = None
        self._seq = None

    def step(self, throttle: int, yaw: int, now: float, seq: int | None) -> tuple[int, int]:
        elapsed = .020 if self._last_tick is None else max(0., min(.020, now - self._last_tick))
        self._last_tick = now
        if seq is None or seq == self._seq:
            elapsed = 0.
        self._seq = seq
        return (self.forward.advance(throttle, now, round(1500 * elapsed)),
                self.turn.advance(yaw, now, round(3000 * elapsed)))


def standing_heartbeat(throttle: int, yaw: int, *, pan_rate: int, pitch_channel: int) -> bytes:
    """Compose one standing owner word for offline integration, never a folded packet.

    Drive and pan rate are signed thousandths. The pitch controller supplies
    the absolute channel (including its own level offset). No head target or
    estimate of where the wearer is looking participates in steering.
    """
    for value in (throttle, yaw, pan_rate):
        if type(value) is not int or not -1000 <= value <= 1000:
            raise ValueError("Expected an integer stick in -1000..1000")
    if type(pitch_channel) is not int or not 0 <= pitch_channel <= 62:
        raise ValueError("Expected absolute pitch channel 0..62")
    # Low gear, avoidance requested, roll 31, standing height 16. All
    # action, automatic jump, third-person and pitch-stick bits stay clear.
    word = ((1000 + throttle) | (1000 + yaw) << 11 | (1000 + pan_rate) << 22
            | pitch_channel << 33 | 31 << 39 | 16 << 45 | 1 << 56)
    return word.to_bytes(8, "little")
