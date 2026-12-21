"""Attended standing pitch trial from the Mac keyboard. No headset, no video.

Beni must already be standing, level and steady, stood up by the owner in
Pilot. This module never asks Beni to stand, fold, pause, drive, turn, roll,
change height, jump or flip. Only the pitch channel can leave centre, by at
most STEPS counts, in absolute angle mode. Never loaded by the preview,
folded pan or driving bridge.
"""
from __future__ import annotations

from collections import Counter
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import statistics
import sys
import time

from . import paired, paired_runtime, pilot
from .feedback import Feedback, ROBOT, MODE, POWER, BATCH


CENTRE = 31           # pitch channel centre. In angle mode this asks for level.
STEPS = 16            # largest pitch offset in channel counts, either way
RAMP = .060           # seconds per count while changing the request
PERIOD = .020         # heartbeat spacing, as the phone app
HOLD = 5.0            # level only, before any pitch request
DWELL = 2.0           # seconds at the full offset
REST = 3.0            # level between and after the two offsets
SETTLE = 1.0          # level heartbeats after the sequence or any stop
SWEEP = 8             # CENTRE: largest count above centre, stepped one count at a time
SWEEP_HOLD = 1.0      # CENTRE: level hold before the first step
SWEEP_DWELL = 3.0     # CENTRE: seconds at each step
SWEEP_TAIL = 2.0      # CENTRE: the last seconds of each step that the report summarises
# RANGE: real steps across the whole pitch channel that headset follow uses.
RANGE_STEPS = CENTRE  # 31 counts either way, 63 audited words
RANGE_NEUTRAL = 4     # reads level (CENTRE sweep 19:01)
RANGE_UP = (8, 12, 16, 20, 24, 28, 31)
RANGE_DOWN = (0, -4, -8, -12, -16, -20, -24, -28, -31)
RANGE_HOLD = 2.5      # seconds at each count
RANGE_TAIL = 1.0      # the last seconds of each step that the table summarises
RANGE_DITHER = 1.0    # a count unchanged this long toggles one count toward centre
RANGE_AT = (.1, .2, .3, .5, 1.0)
STANDING = 3
# Tenths of a degree from the level baseline, wide enough not to trip in normal use. Beni poses itself up to about 20 degrees either
# way, so 25 stays a fall or fault stop.
PITCH_LIMIT = 250
# The 15 degree stop applies only from 2 s after the Mac
# starts commanding level, so Beni's own lean or rocking does not block the start.
TAKEOVER_GRACE = 2.0  # seconds after takeover before the pitch stop applies
ROLL_LIMIT = 80
SPEED_LIMIT = 30      # cm/s, three consecutive readings. Balancing alone read up to 13.
TRAVEL_LIMIT = .30    # metres on either reported distance counter, plus the allowance below
ROCKING = .10         # m/s. The counters add up balance rocking: 0.29 m in a 5 s level hold.
MODES = dict(current_mode=1, sub_mode=0, is_locked=0, is_paused=0, ego_active=0,
             manual_state_byte0=0)
COLUMNS = ["ms", "phase", "request", "state", "cm_s", "pitch_tenths", "roll_tenths",
           "heading_tenths", "height", "trip_m", "session_m", "obstacle_cm"]


PROMPTS = {
    "check": "Reading status. Nothing sent yet.",
    "hold": "Level requests only. Beni should not move.",
    "above ramp": "Pitch request ABOVE centre.",
    "below ramp": "Pitch request BELOW centre.",
    "above again ramp": "Pitch request ABOVE centre, second time.",
    "rest": "Level request.",
    "settle": "Level requests, then letting go.",
    "release": "Back to level, one count at a time.",
    **{f"k{k}": f"Request {k} count{'s' if k > 1 else ''} above centre." for k in range(1, SWEEP+1)},
}


class Stop(RuntimeError):
    pass


def words(media, steps=STEPS, gear=1):
    """Precompute and audit the entire allowlist. Only the pitch channel can vary.
    gear: bits 56-57, the speed gear (nebi 0.2.0: Soft 0, Standard 1, Sport 2); Standard so far."""
    if not 0 < steps <= CENTRE or gear not in (0, 1, 2):
        raise Stop("Unexpected standing control format")
    result = {}
    for k in range(-steps, steps+1):
        word = media.RcHeartbeat(ch3=CENTRE+k, nav_flag=gear).pack()
        # Standing requested (no fold lock, no pause), both drive axes and the
        # head centred, roll centred, default height, low gear, avoidance on,
        # absolute pitch mode, no jump, flip or third-person steering.
        expected = (1000 | 1000 << 11 | 1000 << 22 | (CENTRE+k) << 33 | 31 << 39
                    | 16 << 45 | gear << 56)
        if word != expected.to_bytes(8, "little"):
            raise Stop("Unexpected standing control format")
        result[k] = word
    if len(set(result.values())) != 2*steps+1:
        raise Stop("Unexpected standing control format")
    return result


FUNCTION = "device/status/function/status"
HMS_EVENT = "device/status/hms/event_broadcast"
HMS_SNAPSHOT = "device/status/hms/active_snapshot"
EXTRA_TOPICS = (FUNCTION, HMS_EVENT, HMS_SNAPSHOT)
GEAR_NAMES = {0: "Soft", 1: "Standard", 2: "Sport"}          # bits 56-57 of the drive word
SPORT_MODE_NAMES = {1: "Soft", 2: "Standard", 3: "Sport"}    # RobotStatus.sport_mode readback


def fault_text(code, instance):
    try:
        from nebi.catalog.faults import fault_summary
        return fault_summary(code, instance)[2]
    except Exception:
        return f"fault 0x{code & 0xFFFFFFFF:08X}"


class Watch:
    """Every authenticated status. A reading can stop the trial, never extend it."""

    def __init__(self):
        self.feedback = Feedback()
        self.rows = []
        self.last = {}
        self.unreadable = 0
        self.ok_since = None
        self.baseline = None
        self.takeover = None          # Mac time the first level heartbeat was due
        self.takeover_pitch = None    # body pitch in tenths at takeover
        self.grace_pitch = None       # body pitch in tenths when the pitch stop began to apply
        self.origin = None
        self.start_travel = None
        self.travel_stop = True       # DRIVE replaces the 0.30 m marks stop with its own accounting
        self.speed_limit = SPEED_LIMIT    # HEADDRIVE raises it to its cap speed + 30 cm/s
        self.wheel_limit = 6.         # rad/s on either wheel; FPV lifts it
        self.travel_since = 0
        self.label = ("check", 0)
        self.allow_ego = True
        self.modes = []
        self.topics = {}              # every status topic seen and how often (log only)
        self.stunt_until = None       # a commanded jump or flip: no tilt, lean or wheel stop until then
        self.extras = []              # (Mac time, name, value) on each change: gear, avoidance, faults
        self._extra_last = {}
        self._extra_types = {}

    def _extra(self, now, name, value):
        if self._extra_last.get(name, object()) != value:
            self._extra_last[name] = value
            if len(self.extras) < 5000:
                self.extras.append((now, name, value))

    def _log_extras(self, topic, raw, now):
        """Log only, never a stop: the gear Beni reports, the avoidance flags, function status
        and HMS faults (nebi 0.2.0 names, 21 December 2026)."""
        try:
            if topic == ROBOT:
                data = self.feedback.types[ROBOT].FromString(raw).data
                if data.HasField("sport_mode"):
                    self._extra(now, "sport_mode", int(data.sport_mode))
                if data.HasField("abnormal_flags"):
                    self._extra(now, "robot_abnormal_flags", int(data.abnormal_flags))
                return
            if topic == POWER:
                # battery and power faults, at each change (the falls of 21 December)
                data = self.feedback.types[POWER].FromString(raw).data
                for key, name in (("soc", "battery_percent"), ("power_bits", "power_bits"),
                                  ("abnormal_flags", "power_abnormal_flags")):
                    try:
                        present = data.HasField(key)
                    except ValueError:              # a plain (non-optional) field
                        present = hasattr(data, key)
                    if present:
                        self._extra(now, name, int(getattr(data, key)))
                return
            if topic == MODE:
                data = self.feedback.types[MODE].FromString(raw).data
                if data.HasField("obstacle_avoidance_flags"):
                    self._extra(now, "obstacle_avoidance_flags", int(data.obstacle_avoidance_flags))
                return
            if topic not in EXTRA_TOPICS:
                return
            kind = self._extra_types.get(topic)
            if kind is None:
                from nebi.catalog.registry import CATALOG
                kind = self._extra_types[topic] = CATALOG.get_proto_class(topic.removeprefix("device"))
            message = kind.FromString(raw)
            data = message.data if message.HasField("data") else message
            if topic == FUNCTION:
                for key in ("speed_gear", "operation_flags", "ctrl_mode"):
                    if data.HasField(key):
                        self._extra(now, key, int(getattr(data, key)))
            elif topic == HMS_EVENT:
                code, instance = int(data.fault_code), int(data.instance_id)
                self._extra(now, "hms_event", [f"0x{code:08X}", instance, int(data.kind),
                                               int(data.severity), fault_text(code, instance)])
            elif topic == HMS_SNAPSHOT:
                codes = [f"0x{int(c):08X}" for c in data.fault_codes]
                texts = [fault_text(int(c), int(i)) for c, i in zip(data.fault_codes, data.instance_ids)]
                self._extra(now, "hms_active", [codes, texts])
        except Exception:
            self._extra(now, "unreadable_" + topic.rsplit("/", 1)[-1], True)

    def observe(self, topic, raw, now):
        self.topics[topic] = self.topics.get(topic, 0) + 1
        if topic in (ROBOT, MODE, POWER) or topic in EXTRA_TOPICS:
            self._log_extras(topic, raw, now)
        if topic not in (ROBOT, MODE, POWER, BATCH):
            return
        # The transport swallows callback exceptions. Count the failure instead.
        try:
            self.feedback.observe(topic, raw, now)
            entry = self.feedback.latest.get(topic)
            if entry is None:
                self.unreadable += 1
                return
            self.last[topic] = now
            if topic == MODE:
                state = [entry[1].get(k) for k in MODES]
                if not self.modes or self.modes[-1][2:] != state:
                    self.modes.append([now, self.label[0], *state])
            if topic != ROBOT:
                return
            fields = entry[1]
            data = self.feedback.types[ROBOT].FromString(raw).data

            def metres(name):
                value = getattr(data, name)
                return value if data.HasField(name) and math.isfinite(value) and value >= 0 else None
            if self.origin is None:
                self.origin = now
            self.rows.append((now, *self.label, fields.get("robot_state"), fields.get("velocity"),
                              fields.get("pitch_angle"), fields.get("roll_angle"),
                              fields.get("gimbal_angle"),
                              int(data.height) if data.HasField("height") else None,
                              metres("trip_odom_dis"), metres("session_odom_dis"),
                              # Nearest obstacle Beni reports (cm); 65535 or missing: no reading.
                              # The FORWARD test logs it: +ch0 never moved Beni on 20 December.
                              int(data.obstacle_dis) if data.HasField("obstacle_dis")
                              and data.obstacle_dis < 65535 else None))
        except Exception:
            self.unreadable += 1

    def problem(self, now):
        """The first reason this status cannot support a pitch request."""
        if self.unreadable or any(self.feedback.rejected.values()):
            return "Unreadable status"
        latest = self.feedback.latest
        for topic, limit, label in ((ROBOT, .4, "Body"), (MODE, .6, "Mode"), (POWER, 3.5, "Power")):
            if topic not in latest or not 0 <= now-latest[topic][0] <= limit:
                return label + " status missing or late"
        body, mode, power = (latest[k][1] for k in (ROBOT, MODE, POWER))
        if body.get("robot_state") != STANDING:
            return f"Beni is not standing (state {body.get('robot_state')})"
        if body.get("abnormal_flags") != 0:
            return "Body reports a fault"
        for key, want in MODES.items():
            if key == "ego_active" and self.allow_ego and mode.get(key) in (0, 1):
                continue
            if mode.get(key) != want:
                if key == "ego_active":
                    return "Beni's autonomous interaction is still active"
                return f"Camera Manual with separate steering unconfirmed ({key}={mode.get(key)})"
        if (not 26 <= power.get("soc", 0) <= 100 or power.get("abnormal_flags") != 0
                or "power_bits" not in power):
            return ("Battery low, faulty or unknown "
                    f"(charge {power.get('soc')}%, power bits {power.get('power_bits')}, "
                    f"flags {power.get('abnormal_flags')})")
        stunt = self.stunt_until is not None and now < self.stunt_until
        if (not stunt and BATCH in latest
                and max(abs(latest[BATCH][1][k]) for k in ("left_rad_s", "right_rad_s")) > self.wheel_limit):
            return "Wheels turning fast"
        pitch, roll, speed = body.get("pitch_angle"), body.get("roll_angle"), body.get("velocity")
        if None in (pitch, roll, speed):
            return "Body attitude or speed unavailable"
        level = self.baseline or (0, roll)
        if stunt:
            return None                   # a jump or flip pitches, rolls and spins the wheels
        # No pitch stop before takeover or during the grace after it. Every other check applies.
        if self.takeover is not None and now-self.takeover >= TAKEOVER_GRACE:
            if self.grace_pitch is None:
                self.grace_pitch = pitch
            if abs(pitch-level[0]) > PITCH_LIMIT:
                return "Pitch beyond the trial limit"
        if abs(roll-level[1]) > ROLL_LIMIT:
            return "Roll changed"
        recent = [row[4] for row in self.rows[-3:]]
        if len(recent) == 3 and all(v is not None and abs(v) >= self.speed_limit for v in recent):
            return "Beni is travelling"
        if self.start_travel and self.travel_stop:
            for start, value in zip(self.start_travel, self.rows[-1][9:11]):
                if (start is not None and value is not None
                        and abs(value-start) > TRAVEL_LIMIT+ROCKING*max(0, now-self.travel_since)):
                    return "Beni moved off its marks"
        return None

    def steady(self, now):
        """A level baseline from 1.5 s of continuous good status. Checked once, before any packet."""
        issue = self.problem(now)
        if issue:
            self.ok_since = None
            return False
        if self.ok_since is None:
            self.ok_since = now
        rows = [row for row in self.rows if row[0] >= self.ok_since]
        if now-self.ok_since < 1.5 or len(rows) < 10:
            return False
        # Beni nods about 8 degrees either way by itself while nobody drives it, so the
        # takeover no longer waits for level. The pitch baseline is held near true level.
        self.baseline = (max(-20, min(20, statistics.median(r[5] for r in rows))),
                         statistics.median(r[6] for r in rows))
        self.start_travel = self.rows[-1][9:11]
        self.travel_since = now
        self.takeover = now
        self.takeover_pitch = self.feedback.latest[ROBOT][1].get("pitch_angle")
        return True


class Nod:
    """Time only. Status can end the sequence but cannot start, repeat or enlarge a request."""

    def __init__(self, nod):
        self.plan = [("hold", 0, HOLD)]
        if nod:
            travel = STEPS*RAMP
            for name, sign in (("above", 1), ("below", -1), ("above again", 1)):
                self.plan += [(name+" ramp", sign, travel), (name, sign, DWELL),
                              (name+" release", sign, travel), ("rest", 0, REST)]
        self.phase = "check"
        self.began = self.started = None
        self.index = 0
        self.reason = None
        self.events = []
        self.complete = False

    def note(self, now, text):
        self.events.append([round((now-self.began)*1000) if self.began is not None else 0, text])

    def stop(self, now, reason):
        if self.phase in ("settle", "done"):
            return
        self.reason = self.reason or reason
        self.note(now, "stopped: " + reason)
        if self.phase == "check":
            self.phase = "done"    # nothing was sent, so there is nothing to level
        else:
            self.phase, self.started = "settle", now

    def tick(self, now, watch):
        if self.began is None:
            self.began = now
        if self.phase == "done":
            return
        if self.phase == "check":
            if watch.steady(now):
                self.phase, self.started = self.plan[0][0], now
                self.note(now, "status steady, level heartbeats begin")
            elif now-self.began > 12:
                self.stop(now, watch.problem(now) or "Beni was not level and steady")
            return
        # Autonomous interaction reads 1 whenever Beni stands with no Pilot driving, and
        # stayed 1 through a completed level hold. It is Beni's ambient movement, so 0 or 1
        # is accepted throughout and recorded. Any other value still stops the sequence.
        watch.allow_ego = True
        issue = watch.problem(now)
        if issue:
            self.stop(now, issue)
        if self.phase == "settle":
            if now-self.started >= SETTLE:
                self.phase = "done"
            return
        while now-self.started >= self.plan[self.index][2]:
            self.started += self.plan[self.index][2]
            self.index += 1
            if self.index == len(self.plan):
                self.complete = True
                self.note(now, "sequence finished")
                self.phase, self.started = "settle", now
                return
            self.phase = self.plan[self.index][0]
            self.note(now, self.phase)

    def request(self, now):
        """Pitch offset in counts for this heartbeat, or None while nothing may be sent."""
        if self.phase in ("check", "done"):
            return None
        if self.phase == "settle":
            return 0
        name, sign, _ = self.plan[self.index]
        counts = min(STEPS, int((now-self.started)/RAMP)+1)
        if name.endswith(" ramp"):
            return sign*counts
        if name.endswith(" release"):
            return sign*(STEPS-counts)
        return sign*STEPS


class Centre(Nod):
    """CENTRE: level for 1 s, then 1, 2 ... SWEEP counts above centre for 3 s each, back to 0.

    Each step is one count from the last, so the request never changes faster than RAMP.
    Same stop rules as NOD."""

    def __init__(self):
        super().__init__(False)
        self.plan = ([("hold", 0, SWEEP_HOLD)]
                     + [(f"k{k}", k, SWEEP_DWELL) for k in range(1, SWEEP+1)]
                     + [("release", SWEEP, SWEEP*RAMP)])
        self.starts = {}

    def note(self, now, text):
        super().note(now, text)
        if text in [name for name, _, _ in self.plan]:
            self.starts.setdefault(text, now)
        elif text == "status steady, level heartbeats begin":
            self.starts.setdefault("hold", now)

    def request(self, now):
        if self.phase in ("check", "done"):
            return None
        if self.phase == "settle":
            return 0
        name, k, _ = self.plan[self.index]
        if name == "release":
            return max(0, SWEEP-(int((now-self.started)/RAMP)+1))
        return k


class Range(Nod):
    """RANGE: from level (k=4), straight steps up to 31, back to 4, down to -31, back to 4.

    Each count is held RANGE_HOLD s, with the follow's one-count keep-alive. The end and any
    stop return to 0 one count per RAMP, then SETTLE s of 0. Same stop rules as NOD."""

    def __init__(self):
        super().__init__(False)
        level = RANGE_NEUTRAL
        self.plan = ([("r4", level, RANGE_HOLD)]
                     + [(f"r{k}", k, RANGE_HOLD) for k in RANGE_UP]
                     + [("r4 back", level, RANGE_HOLD)]
                     + [(f"r{k}", k, RANGE_HOLD) for k in RANGE_DOWN]
                     + [("r4 end", level, RANGE_HOLD)])
        self.starts = {}
        self.k = 0
        self.moved = None
        self.dither = False
        self.toggles = 0

    def note(self, now, text):
        super().note(now, text)
        if text in [name for name, _, _ in self.plan]:
            self.starts.setdefault(text, now)
        elif text == "status steady, level heartbeats begin":
            self.starts.setdefault("r4", now)

    def tick(self, now, watch):
        if self.phase == "settle" and self.k:
            self.started = now         # SETTLE counts once the request is level
        super().tick(now, watch)

    def request(self, now):
        if self.phase in ("check", "done"):
            return None
        if self.phase == "settle":
            self.dither = False
            if self.k and (self.moved is None or now-self.moved >= RAMP):
                self.k += -1 if self.k > 0 else 1
                self.moved = now
            return self.k
        _, base, _ = self.plan[self.index]

        def want():
            toward = -1 if base > 0 else 1 if base < 0 else -1
            return base + (toward if self.dither else 0)
        if self.k == want() and self.moved is not None and now-self.moved >= RANGE_DITHER:
            self.dither = not self.dither
            self.toggles += 1
        elif self.k not in (base, base + (-1 if base > 0 else 1 if base < 0 else -1)):
            self.dither = False        # a new step: jump straight to its count
        goal = want()
        if self.k != goal:
            self.k, self.moved = goal, now
        return self.k


def range_steps(watch, trial):
    """RANGE: per step, steady pitch, timing of the response and the ego flag."""
    ego_index = 2+list(MODES).index("ego_active")
    result, previous = [], None
    for name, k, _ in trial.plan:
        rows = [r for r in watch.rows if r[1] == name]
        if not rows:
            break
        start, end = trial.starts.get(name, rows[0][0]), rows[-1][0]
        pitch = [(r[0], r[5]/10) for r in rows if r[5] is not None]
        tail = [v for t, v in pitch if t >= end-RANGE_TAIL]
        final = statistics.median(tail) if tail else None
        before = previous if previous is not None else (pitch[0][1] if pitch else None)

        def at(t):
            later = [v for tt, v in pitch if tt >= start+t]
            return later[0] if later else None
        timing = dict(t63_s=None, t90_s=None, overshoot_deg=None)
        if final is not None and before is not None and abs(final-before) >= .5:
            change = final-before
            for share, key in ((.63, "t63_s"), (.9, "t90_s")):
                hit = next((t for t, v in pitch if (v-before)/change >= share), None)
                timing[key] = None if hit is None else round(hit-start, 3)
            beyond = max((v-final)*math.copysign(1, change) for _, v in pitch)
            timing["overshoot_deg"] = round(max(0., beyond), 2)
        flags = [m for m in watch.modes if m[0] <= end]
        state = next((m[ego_index] for m in reversed(flags) if m[0] <= start), None)
        on, at_t = 0., start
        for m in flags:
            if m[0] > start:
                on += (m[0]-at_t) if state == 1 else 0
                state, at_t = m[ego_index], m[0]
        on += (end-at_t) if state == 1 else 0
        heights = [r[8] for r in rows if r[8] is not None]
        speeds = [r[4] for r in rows if r[4] is not None]
        result.append(dict(
            step=name, request=k, readings=len(rows), held_s=round(end-start, 2),
            pitch_deg=(dict(median=round(final, 2), min=min(tail), max=max(tail)) if tail else None),
            pitch_after_s={str(t): at(t) for t in RANGE_AT}, **timing,
            ego_share=round(on/(end-start), 3) if end > start else None,
            height_median=statistics.median(heights) if heights else None,
            speed_cm_s=dict(min=min(speeds), max=max(speeds)) if speeds else None))
        previous = final if final is not None else previous
    return result


def range_fit(table):
    """Degrees of reported pitch per count each side of level, and where the tilt stops growing.

    Reported pitch is positive camera-down, so up counts give negative pitch."""
    level = [s["pitch_deg"]["median"] for s in table if s["request"] == RANGE_NEUTRAL and s["pitch_deg"]]
    zero = statistics.median(level) if level else 0.
    result = {}
    for side, counts in (("up", RANGE_UP), ("down", RANGE_DOWN)):
        points = [(s["request"], s["pitch_deg"]["median"]) for s in table
                  if s["request"] in counts and s["pitch_deg"]]
        points.sort(key=lambda p: abs(p[0]-RANGE_NEUTRAL))
        tilt = [(k, abs(v-zero)) for k, v in points]
        fit = None
        if len(points) >= 2:
            xs = [k-RANGE_NEUTRAL for k, _ in points]
            ys = [v-zero for _, v in points]
            mx, my = sum(xs)/len(xs), sum(ys)/len(ys)
            den = sum((x-mx)**2 for x in xs)
            fit = round(sum((x-mx)*(y-my) for x, y in zip(xs, ys))/den, 3) if den else None
        saturation = None
        for i, (k, value) in enumerate(tilt):
            if all(t <= value+.5 for _, t in tilt[i+1:]) and i+1 < len(tilt):
                saturation = k
                break
        result[side] = dict(deg_per_count=fit, saturates_at=saturation,
                            largest_tilt_deg=round(max((t for _, t in tilt), default=0), 2),
                            points=points)
    result["level_deg"] = round(zero, 2)
    return result


def print_range(report):
    """RANGE: the step table and the fit, as Terminal shows them."""
    print("  step      k  median   min    max  " + "  ".join(f"@{t}s" for t in RANGE_AT)
          + "   t63   t90  over  ego  height  speed")
    for step in report["range_steps"]:
        pitch = step["pitch_deg"] or {}

        def f(v, width=6):
            return f"{v:+{width}.1f}" if isinstance(v, (int, float)) else " "*(width-1) + "-"
        after = "  ".join(f(step["pitch_after_s"][str(t)], 5) for t in RANGE_AT)
        speed = step["speed_cm_s"] or {}
        print(f"  {step['step']:<8}{step['request']:>3} {f(pitch.get('median'))}"
              f" {f(pitch.get('min'))} {f(pitch.get('max'))}  {after}"
              f"  {step['t63_s'] if step['t63_s'] is not None else '-':>5}"
              f" {step['t90_s'] if step['t90_s'] is not None else '-':>5}"
              f" {f(step['overshoot_deg'], 5)} {step['ego_share']}"
              f"  {step['height_median']}  {speed.get('min')} to {speed.get('max')}")
    fit = report["range_fit"]
    for side in ("up", "down"):
        value = fit[side]
        print(f"  {side}: {value['deg_per_count']} deg per count, largest tilt"
              f" {value['largest_tilt_deg']} deg, stops growing at k={value['saturates_at']}")
    print("  Reported pitch is positive when the camera points down.")


def steps(watch, trial):
    """CENTRE: one summary per step from the status rows labelled with that step."""
    ego_index = 2+list(MODES).index("ego_active")
    result = []
    for name, k, _ in trial.plan:
        if not name.startswith("k"):
            continue
        rows = [r for r in watch.rows if r[1] == name]
        if not rows:
            break
        start, end = trial.starts.get(name, rows[0][0]), rows[-1][0]
        tail = [r[5] for r in rows if r[0] >= end-SWEEP_TAIL and r[5] is not None]
        # The flag in force when the step began, plus every change during it.
        before = [m[ego_index] for m in watch.modes if m[0] <= start]
        during = [m[ego_index] for m in watch.modes if start < m[0] <= end]
        seen = sorted({*before[-1:], *during})

        def spread(index):
            values = [r[index] for r in rows if r[index] is not None]
            return dict(min=min(values), max=max(values)) if values else None
        result.append(dict(
            step=name, request=k, readings=len(rows), held_s=round(end-start, 2),
            pitch_deg=(dict(median=round(statistics.median(tail)/10, 2), min=min(tail)/10,
                            max=max(tail)/10) if tail else None),
            ego_active=seen, height=spread(8), speed_cm_s=spread(4)))
    return result


class StandingLink:
    """The pinned owner transport with no general requests or automatic RC data."""

    def __init__(self, send, identity, watch, transport, media, steps=STEPS, extend=None):
        class Session(transport.AppCore):
            def request(self, *args, **kwargs):
                raise Stop("Requests disabled")

            def put_plain(self, *args, **kwargs):
                raise Stop("Publications disabled")

        if extend is not None:
            Session = extend(Session)  # noqa: N806  only the camera check adds video requests
        self.frames = words(media, steps)
        self.core = Session(send, *identity, log=lambda _: None)
        self.watch = watch
        self.authenticated = False
        self.received = None
        self.opened = None
        self.next_frame = 0
        self.sent = Counter()
        self.log = []                 # (Mac time, k) of every heartbeat sent
        self.word_log = []            # (Mac time, word hex) at each change of the word sent
        self.core.on_plain = self.observe
        self.core.start()

    def observe(self, topic, raw):
        if self.ready:
            self.watch.observe(topic, raw, self.received)

    @property
    def ready(self):
        return self.core.state == "ready" and self.core.ucp.connected

    def receive(self, data, stamp):
        if self.authenticated and not self.ready:
            raise Stop("Robot disconnected")
        self.received = stamp
        self.core.on_dgram(data)
        if self.authenticated and not self.ready:
            raise Stop("Robot disconnected")
        self.authenticated |= self.ready

    def _send(self, k):
        # Install only for this synchronous, unreliable heartbeat. UCP.tick
        # and the retransmit queue never receive a request to repeat.
        ucp = self.core.ucp
        if not self.ready or ucp.hb_payload is not None:
            raise Stop("Unexpected control state")
        frame = self.frames[k]
        self._word(frame)
        try:
            ucp.hb_payload = lambda: frame
            ucp.ack()
            self.sent[k] += 1
        finally:
            ucp.hb_payload = None

    def update(self, trial, now):
        ucp = self.core.ucp
        if self.opened is None:
            self.opened = now
        if ucp.hb_payload is not None or ucp.st.get("deliver_err", 0):
            raise Stop("Owner transport fault")
        if self.authenticated and not self.ready:
            raise Stop("Robot link lost")
        if self.core.state == "closed":
            raise Stop("Robot closed session")
        if not self.ready:
            if now-self.opened > 7:
                raise Stop("Owner authentication timed out")
            self.core.tick()
            return
        self.core.tick()
        trial.tick(now, self.watch)
        if ucp.rx_hold and trial.phase not in ("check", "settle", "done"):
            # Buffered status released later must not look like fresh readings.
            trial.stop(now, "Radio gap")
        k = trial.request(now)
        self.watch.label = (trial.phase, k or 0)
        if k is not None and now >= self.next_frame:
            self.sending_at = now
            self._send(k)
            self.log.append((now, k))
            # A true 50 Hz: the next slot follows the last slot; after a gap longer than a
            # period the grid restarts from now, so there is never a burst to catch up.
            late = now - self.next_frame
            self.next_frame = now + PERIOD if late >= PERIOD else self.next_frame + PERIOD

    def _word(self, frame):
        """Log the heartbeat word as sent, at each change."""
        if not isinstance(frame, (bytes, bytearray)) or len(self.word_log) >= 200000:
            return
        word = bytes(frame).hex()
        if not self.word_log or self.word_log[-1][1] != word:
            self.word_log.append((getattr(self, "sending_at", 0.), word))

    def close(self):
        # Best effort level requests, then release the session. Beni keeps
        # standing by itself afterwards, as it does when Pilot closes.
        try:
            if sum(self.sent.values()) and self.ready:
                for _ in range(5):
                    self._send(0)
                    time.sleep(PERIOD)
        finally:
            self.core.close()


def analyse(watch, trial, nod):
    """What the status showed. Never a calibration, limit or permission."""
    origin = watch.origin or 0
    rows = [[round((r[0]-origin)*1000), *r[1:]] for r in watch.rows]

    def pitch(phase, tail=None):
        values = [(r[0], r[5]) for r in watch.rows if r[1] == phase and r[5] is not None]
        if tail and values:
            values = [v for v in values if v[0] >= values[-1][0]-tail]
        return round(statistics.median(v for _, v in values)/10, 2) if len(values) >= 5 else None

    def spread(index, phases):
        values = [r[index] for r in watch.rows if r[1] in phases and r[index] is not None]
        return dict(min=min(values), max=max(values)) if values else None
    result = dict(level_pitch_deg=pitch("hold", 3.0), rows=rows, columns=COLUMNS)
    result["mode_changes"] = dict(columns=["ms", "phase", *MODES],
                                  rows=[[round((m[0]-origin)*1000), *m[1:]] for m in watch.modes])
    ego = [m[2+list(MODES).index("ego_active")] for m in watch.modes]
    result["autonomous_interaction"] = dict(at_start=ego[0] if ego else None,
                                            at_end=ego[-1] if ego else None)
    result["hold_speed_cm_s"] = spread(4, ("hold",))
    result["height_before_and_during"] = dict(check=spread(8, ("check",)), hold=spread(8, ("hold",)))
    travel = {}
    for index, name in ((9, "trip"), (10, "session")):
        values = [r[index] for r in watch.rows if r[1] != "check" and r[index] is not None]
        if len(values) >= 2:
            travel[name] = dict(net_mm=round(1000*(values[-1]-values[0]), 1),
                                range_mm=round(1000*(max(values)-min(values)), 1))
    result["travel"] = travel
    # Log only (nebi 0.2.0 names): the gear Beni reports, the avoidance flags, function status,
    # HMS faults, and every status topic that arrived with how often.
    result["status_extras"] = [[round((t-origin)*1000), name, value]
                               for t, name, value in getattr(watch, "extras", [])]
    result["status_topics"] = dict(getattr(watch, "topics", {}))
    result["takeover"] = dict(
        ms=round((watch.takeover-origin)*1000) if watch.takeover is not None else None,
        grace_s=TAKEOVER_GRACE,
        pitch_deg=watch.takeover_pitch/10 if watch.takeover_pitch is not None else None,
        pitch_after_grace_deg=watch.grace_pitch/10 if watch.grace_pitch is not None else None,
        baseline_pitch_deg=watch.baseline[0]/10 if watch.baseline else None)
    if nod and result["level_pitch_deg"] is not None:
        change = {}
        for name in ("above", "below", "above again"):
            value = pitch(name, 1.5)
            if value is not None:
                change[name] = round(value-result["level_pitch_deg"], 2)
        result["pitch_change_deg"] = change
        after = pitch("rest", 1.5)
        result["level_after_deg"] = after
        up, down = change.get("above"), change.get("below")
        if up is None or down is None:
            finding = "The sequence ended before both requests were held."
        elif min(abs(up), abs(down)) >= 1.2 and up*down < 0:
            finding = (f"Reported pitch followed both requests. A request above centre read "
                       f"{up:+.1f}°, below centre {down:+.1f}°.")
        elif max(abs(up), abs(down)) < .8:
            finding = "Reported pitch did not follow the requests."
        else:
            finding = f"Unclear response. Above centre {up:+.1f}°, below centre {down:+.1f}°."
        if "above again" in change:
            finding += f" Second request above centre {change['above again']:+.1f}°."
        result["finding"] = finding
    return result


def analyse_hold(watch):
    """CENTRE: median pitch over the whole 1 s level hold."""
    values = [r[5] for r in watch.rows if r[1] == "hold" and r[5] is not None]
    return round(statistics.median(values)/10, 2) if values else None


def session(robot, identity, runtime, trial, watch, report, clock=time.monotonic, keys=sys.stdin,
            steps=STEPS):
    link = None
    last = None
    try:
        link = StandingLink(robot.send, identity, watch, *runtime, steps=steps)
        while trial.phase != "done":
            ready, _, _ = select.select([robot, keys], [], [], .003)
            now = clock()
            if keys in ready:
                keys.readline()
                if trial.phase == "check":
                    raise Stop("Stopped in Terminal")
                trial.stop(now, "Stopped in Terminal")
            if robot in ready:
                link.receive(robot.recv(65535), now)
            link.update(trial, clock())
            if trial.phase != last:
                last = trial.phase
                if last in PROMPTS:
                    print("  " + PROMPTS[last], flush=True)
    finally:
        if link:
            try:
                link.close()
            finally:
                report["sent"] = {str(k): v for k, v in sorted(link.sent.items())}
                report["authenticated"] = link.authenticated


def recent_level(folder, now=None):
    """A completed level-only run from the last two hours on this Mac."""
    now = time.time() if now is None else now
    for path in folder.glob("Beni-nod-level-*.json"):
        try:
            if 0 <= now-path.stat().st_mtime <= 7200 and json.loads(path.read_text()).get("complete") is True:
                return True
        except (OSError, ValueError):
            continue
    return False


def run(folder):
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   Standing nod from the Mac   •   Supervised test")
    print()
    print("LEVEL  The Mac takes a standing Beni and asks only for level for 5 seconds.")
    print("NOD    The same, then one small pitch request each way, 2 seconds each.")
    print("       NOD needs a completed LEVEL run from the last two hours.")
    print("CENTRE The Mac holds level for 1 second, then asks for 1, 2, 3 ... 8 counts above")
    print("       centre, 3 seconds each, then comes back to level. About 30 seconds.")
    print("RANGE  The Mac steps Beni's tilt across its whole range, up then down, 2.5 s per")
    print("       step, then back to level. About 50 seconds. Measures Beni's real limits.")
    print()
    print("Beni on a clear, level, hard floor, two metres free on every side, tape by each wheel.")
    print("In Pilot: Camera Manual, separate steering, low gear, default height. Stand Beni up,")
    print("let it settle level, then close Pilot fully. Keep the phone in your hand.")
    print("Join only the Mac to Beni Wi-Fi. No headset. No camera request.")
    print("The Mac never asks Beni to stand, fold, drive, turn, jump or change height.")
    print("Return here stops: the Mac asks for level for a second, then lets go.")
    print("A lost radio link can prevent that request arriving. Beni should level and keep")
    print("standing by itself, as it did when Pilot closed. Fold it in Pilot afterwards.")
    answer = input("\nType LEVEL, NOD, CENTRE or RANGE when Beni is standing with Pilot closed, "
                   "or Return to cancel > ")
    answer = answer.strip().upper()
    if answer == "CENTER":
        answer = "CENTRE"
    if answer not in ("LEVEL", "NOD", "CENTRE", "RANGE"):
        raise Stop("Cancelled")
    nod = answer == "NOD"
    centre = answer == "CENTRE"
    sweep = answer == "RANGE"
    if nod and not recent_level(folder):
        raise Stop("Run LEVEL first. No completed level run in the last two hours.")
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    steps_used = RANGE_STEPS if sweep else STEPS
    words(runtime[1], steps_used)
    identity = paired.load_pair(pilot.PROFILE)
    watch, trial = Watch(), (Range() if sweep else Centre() if centre else Nod(nod))
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope=("standing range steps" if sweep else "standing centre sweep" if centre else
                         "standing nod" if nod else "standing level hold"), complete=False,
                  pitch_counts=RANGE_STEPS if sweep else SWEEP if centre else STEPS if nod else 0)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
        robot.bind((source, 0))
        robot.connect((address, 9007))
        robot.setblocking(False)
        try:
            session(robot, identity, runtime, trial, watch, report, steps=steps_used)
            report["result"] = trial.reason or "sequence complete"
        except (KeyboardInterrupt, Exception) as exc:
            report["result"] = str(exc) if isinstance(exc, Stop) else type(exc).__name__
            raise
        finally:
            report["complete"] = bool(trial.complete and not trial.reason and "result" in report
                                      and report["result"] == "sequence complete")
            report["events_ms"] = trial.events
            report.update(analyse(watch, trial, nod))
            if centre:
                report["level_pitch_deg"] = analyse_hold(watch)
                report["steps"] = steps(watch, trial)
            if sweep:
                report["range_steps"] = range_steps(watch, trial)
                report["range_fit"] = range_fit(report["range_steps"])
                report["dither_toggles"] = trial.toggles
            name = ("Beni-range-" if sweep else "Beni-centre-" if centre else
                    "Beni-nod-level-" if not nod else "Beni-nod-")
            path = folder / time.strftime(name + "%Y%m%d-%H%M%S.json")
            with open(path, "x", opener=lambda n, flags: os.open(n, flags, 0o600)) as out:
                json.dump(report, out, allow_nan=False)
            print()
            print("Result:", report.get("result"))
            print("Requested heartbeats by pitch count", report.get("sent", {}))
            if report["level_pitch_deg"] is not None:
                print(f"Level pitch while the Mac held it {report['level_pitch_deg']:+.1f}°")
            for key, value in report.get("pitch_change_deg", {}).items():
                print(f"  Request {key} centre: reported pitch {value:+.1f}° from level")
            if "finding" in report:
                print("  " + report["finding"])
            for step in report.get("steps", []):
                pitch, height, speed = step["pitch_deg"], step["height"], step["speed_cm_s"]
                print(f"  k={step['request']}  pitch "
                      + (f"median {pitch['median']:+.1f}° ({pitch['min']:+.1f} to {pitch['max']:+.1f})"
                         if pitch else "none")
                      + f"  ego {step['ego_active']}"
                      + (f"  height {height['min']}-{height['max']}" if height else "")
                      + (f"  speed {speed['min']} to {speed['max']} cm/s" if speed else "")
                      + f"  {step['held_s']:.1f} s")
            if sweep:
                print_range(report)
            for key, value in report["travel"].items():
                print(f"  {key} distance counter net {value['net_mm']:+.0f} mm")
            ego = report["autonomous_interaction"]
            print(f"Autonomous interaction flag {ego['at_start']} at the start, {ego['at_end']} at the end.")
            print(f"Saved {path.name}. Check by sight what Beni actually did.")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(Path(sys.argv[1]))
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (Stop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)
    finally:
        print("Fold Beni in Pilot, then rejoin normal Wi-Fi.")
