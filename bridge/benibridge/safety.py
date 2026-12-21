"""Safety layer between accepted headset controls and the robot link."""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from . import wire
from .drive import DriveRamp


@dataclass
class SafetyConfig:
    watchdog_s: float = 0.150
    speed_cap: float = 0.30
    yaw_cap: float = 0.60
    action_settle_s: float = 0.50
    action_lockout_s: float = 3.0
    ramp_drive: bool = False

    def __post_init__(self) -> None:
        if not all(isfinite(value) for value in (
            self.watchdog_s, self.speed_cap, self.yaw_cap, self.action_settle_s, self.action_lockout_s
        )) or self.watchdog_s <= 0 or self.action_settle_s < 0 or self.action_lockout_s < 0:
            raise ValueError("Caps must be finite and safety timers must be valid")
        self.speed_cap = max(0.0, min(1.0, self.speed_cap))
        self.yaw_cap = max(0.0, min(1.0, self.yaw_cap))


@dataclass(frozen=True)
class StickOutput:
    throttle: int = 0
    yaw: int = 0
    head_pan: int = 0
    head_tilt: int = 0
    inhibited: bool = False


class SafetyController:
    def __init__(self, config: SafetyConfig | None = None) -> None:
        self.cfg = config or SafetyConfig()
        self._ramp = DriveRamp() if self.cfg.ramp_drive else None
        self._brake_due = False
        self._last: wire.Control | None = None
        self._last_control_at: float | None = None
        self._aim_enabled = False
        self._released_at_neutral = False
        self._applied = (0, 0)
        self._neutral_since: float | None = None
        self._last_action_seen: int | None = None
        self._last_action_time: float | None = None
        self.last_action_id = 0
        self.last_action_result = wire.RESULT_NONE
        self.state = wire.SAFETY_IDLE

    def reset_client(self) -> None:
        """A new session establishes its own action counter and neutral release."""
        self._last = None
        self._last_control_at = None
        self._last_action_seen = None
        self.last_action_id = 0
        self.last_action_result = wire.RESULT_NONE
        self.state = wire.SAFETY_IDLE
        self.require_neutral_release()
        self._applied = (0, 0)

    def require_neutral_release(self) -> None:
        if any(self._applied):
            self._brake_due = True
        self._released_at_neutral = False
        self._aim_enabled = False
        self._neutral_since = None

    def accepts_sequence(self, seq: int) -> bool:
        return self._last is None or wire.seq_newer(seq, self._last.seq)

    def on_control(self, pkt: wire.Control, now: float, link_ready: bool,
                   *, action_allowed: bool = True, transit_age_s: float = 0) -> int | None:
        """Return one action request when every interlock passes."""
        if not self.accepts_sequence(pkt.seq):
            return None
        if not 0 <= transit_age_s < self.cfg.watchdog_s:
            self.require_neutral_release()
            return None
        if self._last_control_at is not None and now - self._last_control_at >= self.cfg.watchdog_s:
            self.require_neutral_release()
            self._last_action_seen = None
        self._last = pkt
        # Time already spent in transit counts against the same watchdog budget.
        self._last_control_at = now - transit_age_s

        # A release can share a UDP burst with the next press. Remember it
        # until at least one stick tick has actually requested neutral.
        if not pkt.deadman and any(self._applied):
            self._brake_due = True
        if not link_ready or pkt.flags & wire.FLAG_INHIBIT_HEAD:
            self.require_neutral_release()
        else:
            centered = pkt.throttle == 0 and pkt.yaw == 0
            if not pkt.deadman and not pkt.armed and not pkt.action_code:
                # Head aim is independent of the wheel deadman on a healthy session.
                self._aim_enabled = True
                self._released_at_neutral = centered
            if centered and self._applied == (0, 0):
                if self._neutral_since is None:
                    self._neutral_since = now
            else:
                self._neutral_since = None

        previous_id = self._last_action_seen
        self._last_action_seen = pkt.action_id
        if previous_id is None or previous_id == pkt.action_id:
            return None
        self.last_action_id = pkt.action_id
        if pkt.action_code not in wire.VALID_ACTIONS:
            self.last_action_result = wire.RESULT_NONE
        elif not link_ready or not action_allowed:
            self.last_action_result = wire.RESULT_REFUSED_LINK
        elif not pkt.deadman or not self._released_at_neutral:
            self.last_action_result = wire.RESULT_REFUSED_DEADMAN
        elif not pkt.armed:
            self.last_action_result = wire.RESULT_REFUSED_NOT_ARMED
        elif self._neutral_since is None or now - self._neutral_since < self.cfg.action_settle_s:
            self.last_action_result = wire.RESULT_REFUSED_SPEED
        elif self._last_action_time is not None and now - self._last_action_time < self.cfg.action_lockout_s:
            self.last_action_result = wire.RESULT_REFUSED_LOCKOUT
        else:
            self._last_action_time = now
            self.last_action_result = wire.RESULT_REQUESTED
            return pkt.action_code
        return None

    def output(self, now: float, link_ready: bool = True) -> StickOutput:
        """Compute the next robot command. A missing deadman or a fault zeros both drive axes."""
        stale = self._last_control_at is not None and now - self._last_control_at >= self.cfg.watchdog_s
        if stale or not link_ready:
            self.require_neutral_release()
        pkt = self._last
        if link_ready and self._released_at_neutral and pkt is not None and pkt.deadman:
            self.state = wire.SAFETY_DRIVING
            self._applied = (round(pkt.throttle * self.cfg.speed_cap),
                             round(pkt.yaw * self.cfg.yaw_cap))
        else:
            self.state = wire.SAFETY_WATCHDOG if stale else wire.SAFETY_IDLE
            self._applied = (0, 0)
        if self._brake_due:
            self._applied = (0, 0)
            self._brake_due = False
        if self._ramp is not None:
            seq = pkt.seq if self.state == wire.SAFETY_DRIVING else None
            self._applied = self._ramp.step(*self._applied, now, seq)
        if not self._aim_enabled or pkt is None:
            return StickOutput(inhibited=True)
        return StickOutput(*self._applied, pkt.head_pan, pkt.head_tilt)

    @property
    def last_seq(self) -> int:
        return self._last.seq if self._last else 0

    @property
    def last_t_send_us(self) -> int:
        return self._last.t_send_us if self._last else 0
