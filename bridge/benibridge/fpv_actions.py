"""One-shot actions for the paired FPV cockpit. No command queue or extra motion writer."""
from __future__ import annotations

from dataclasses import dataclass
import math

from .feedback import BATCH, MODE, POWER, ROBOT
from .pan_trial import POSE_LIMIT
from .standing_follow import DITHER, NEUTRAL

# Mondo /cmd/rc/joystick, bits 50 and 51..53. Ordinary jump only (bit 62 stays clear).
STUNTS = {"jump": (1, 0), "forward": (0, 1), "back": (0, 2), "left": (0, 3), "right": (0, 4)}
COMMANDS = {*STUNTS, "dance", "horn", "moves"}
SETTLE = .5
COOLDOWN = 3.
DANCE = 2.8
# The tilt and lean stops (Watch.problem) are suspended only for a stunt's own window, from the
# first action word (Claude, build 38). Then the wheels stay held until Beni has been within
# STEADY_DEG of level for STEADY_S, the same rule as resuming after a tilt fault.
WINDOW = {"jump": 1.5, "forward": 3., "back": 3., "left": 3., "right": 3.}
STEADY_TENTHS, STEADY_S = 40, 1.


@dataclass(frozen=True)
class ActionPose:
    angles: tuple[int, int]
    name: str
    index: int


class Actions:
    """One segment. The handset retains cooldowns across segment and network changes."""

    def __init__(self, handset, watch, horn, practice=False):
        self.handset, self.watch, self.horn, self.practice = handset, watch, horn, practice
        self.session = handset.generation
        self.parked = False
        self.menu_since = None
        self.in_menu = False
        self.still_since = None
        self.active = None
        self.remaining = 0
        self.last_status = None
        self.tell_at = 0.
        self.pending = None
        self.need_steady = False
        self.steady_since = None
        self.moves = []               # [name, requested at, result, steady at]

    def pose(self, value):
        # Only zero-axis, current pose replies can keep the Moves panel active.
        self.pending = None
        self.in_menu = isinstance(value, ActionPose) and value.name != "horn"
        # A hold, gap or pause revokes the move, but must never hand steering back
        # to the synthetic zero-yaw menu pose. Only a real pose can do that.
        if self.in_menu:
            self.parked = True
        elif isinstance(value, tuple) and not self.handset.paused:
            self.parked = False
        if isinstance(value, ActionPose):
            if value.name != "moves":
                self.pending = value
            return value.angles
        return value

    def _send(self, text):
        h = self.handset
        h.outbox.append((h.sign(f"pan1 {h.sid} {text}".encode()), h.peer))

    def _block(self, trial, now):
        if not self.in_menu:
            return "drive"
        # Some runners briefly inhibit the wheels on a late robot packet
        # instead of ending the session. Recheck settling after that interval.
        late_until = getattr(trial, "late_until", None)
        if (late_until is not None and now < late_until) or self.watch.problem(now):
            return "status"
        latest = self.watch.feedback.latest
        if latest[POWER][1]["power_bits"] & 2:
            return "charging"
        if latest[MODE][1].get("ego_active") != 0:
            return "auto"
        if trial.last_picture is None or not 0 <= now - trial.last_picture <= .5:
            return "video"
        if trial.caps.practice and not self.practice:
            return "calibrate"
        if getattr(trial, "gear", None) == 2:
            return "gear"                  # never a stunt in Sport
        return None

    def _steady(self, now):
        """After a stunt: True once pitch and roll stayed within STEADY_TENTHS for STEADY_S."""
        rows = getattr(self.watch, "rows", [])
        last = rows[-1] if rows else None
        level = (last is not None and now - last[0] <= .5 and None not in (last[5], last[6])
                 and abs(last[5]) <= STEADY_TENTHS and abs(last[6]) <= STEADY_TENTHS)
        if not level:
            self.steady_since = None
            return False
        if self.steady_since is None:
            self.steady_since = now
        return now - self.steady_since >= STEADY_S

    def _stationary(self, trial, now):
        # Also catch a pivot (zero forward velocity), including a turn commanded by head yaw.
        latest = self.watch.feedback.latest
        t, body = latest[ROBOT]
        if (now - t > .25 or abs(body["velocity"]) >= 10
                or max(abs(body["pitch_angle"]), abs(body["roll_angle"])) > 80):
            return False
        if BATCH in latest:
            t, wheels = latest[BATCH]
            if now - t > .25 or any(abs(wheels[k]) > 1 for k in ("left_rad_s", "right_rad_s")):
                return False
        return (trial.drive_cmd is None and not any(trial.wheels) and not trial.turn.offset
                and not trial.turn.pan_offset and not trial.hand(now) and abs(trial.k - NEUTRAL) <= 1)

    def update(self, trial, now):
        """Called after the normal status/pose checks and before the next heartbeat."""
        h = self.handset
        request, self.pending = self.pending, None
        if (self.session != h.generation or h.paused or trial.phase != "follow" or trial.reason
                or trial.gap or trial.lost or trial.head_at is None or not 0 <= now-trial.head_at <= POSE_LIMIT
                or any(word == "sit" for _, word in h.requests)):
            self.session = h.generation
            self.active = self.still_since = None
            self.in_menu = False
            self.menu_since = None
            return
        if not self.in_menu:
            self.menu_since = None
        elif self.menu_since is None:
            self.menu_since = now
        reason = self._block(trial, now)
        # Even a stalled event loop must never stretch a stunt pulse across a long gap.
        duration = DANCE if self.active == "dance" else .25
        if reason or (self.active and now - self.started >= duration):
            self.active = None
        if self.need_steady and now >= h.motion_until:
            if self._steady(now):
                self.need_steady = False
                trial.note(now, "Beni steady after the move")
                if self.moves:
                    self.moves[-1][3] = now
            else:
                h.motion_until = now + .1  # wheels and moves stay held until Beni is level
                reason = reason or "steady"
        if reason or now < h.motion_until:
            self.still_since = None
            status = reason or ("dance" if self.active == "dance" else "cooldown")
        else:
            if not self._stationary(trial, now):
                self.still_since = None
            elif self.still_since is None:
                self.still_since = now
            settled = self.still_since is not None and now - self.still_since >= SETTLE
            status = "ready" if settled else "settle"
        if request is not None:
            name = request.name
            result = status
            if name == "horn":
                if now < h.horn_until:
                    result = "cooldown"
                elif self.watch.problem(now):
                    result = "status"
                else:
                    h.horn_until = now + 1.
                    result = "requested" if self.practice or self.horn() else "unavailable"
            elif status == "ready" and (name in STUNTS or name == "dance"):
                self.active, self.started = name, now
                self.remaining = 0 if name == "dance" else 10 if name == "jump" else 9
                h.motion_until = now + max(COOLDOWN, WINDOW.get(name, 0.))
                if name in STUNTS:
                    self.watch.stunt_until = now + WINDOW[name]
                    self.need_steady, self.steady_since = True, None
                self.still_since = None
                result = "requested"
                status = "dance" if name == "dance" else "cooldown"
            if name != "horn":
                self.moves.append([name, now, result, None])
            trial.note(now, f"{name} {result}")
            self._send(f"action {request.index} {name} {result}")
        if status != self.last_status or now >= self.tell_at:
            self.last_status, self.tell_at = status, now + .2
            self._send(f"actions {h.index} {status}")

    def holding(self, now):
        return self.parked or now < self.handset.motion_until

    def offset(self, trial):
        """Called once per 50 Hz send, never for closing heartbeats or for unsent loop ticks."""
        if self.active in STUNTS and self.remaining:
            self.remaining -= 1
            return (0, 0, 0, self.active)
        return trial.offset

    def pose_offsets(self, now, table):
        """Two side-to-side sways with four nods, tapering to neutral. Wheels stay centred."""
        if self.active != "dance":
            # Retain FPV's one-count idle dither while choosing a move. Otherwise
            # autonomous interaction may take over after two seconds at constant pitch.
            if self.menu_since is not None and now >= self.handset.motion_until:
                return NEUTRAL - (int((now - self.menu_since) / DITHER) % 2), 0
            return NEUTRAL, 0
        phase = max(0., min(1., (now - self.started) / DANCE))
        envelope = min(1., 6 * phase, 6 * (1 - phase))
        pitch = NEUTRAL + round(12 * envelope * math.sin(8 * math.pi * phase))
        pan = table.counts(5 * envelope * math.sin(4 * math.pi * phase))
        return pitch, pan

    def moves_report(self, watch, runner, origin):
        """Each move asked for: its result, the action words actually sent, and every robot status
        row from 0.5 s before to 5 s after (Beni sends status at about 10 Hz; nothing faster)."""
        def ms(t):
            return None if t is None else round((t - origin) * 1000)
        out = []
        for name, t, result, steady in self.moves:
            rows = [list(r[:9]) for r in getattr(watch, "rows", []) if t - .5 <= r[0] <= t + 5.]
            for r in rows:
                r[0] = ms(r[0])
            out.append(dict(move=name, requested_ms=ms(t), result=result, steady_ms=ms(steady),
                            window_s=WINDOW.get(name), rows=rows,
                            columns=["ms", "phase", "request", "state", "cm_s", "pitch_tenths",
                                     "roll_tenths", "heading_tenths", "height"]))
        return out
