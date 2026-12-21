"""TURN: does a standing Beni turn on the spot, and how much, for a short request on one channel?

Mac only. No headset. The Mac takes a standing Beni exactly as RANGE does and holds it level
(k=4 with the one-count keep-alive). Beni's own camera picture is the only yaw measurement:
the decoder worker compares each picture with the previous one (phase correlation of the left
and right halves at 384x288) and the Mac adds the shifts up into a yaw angle. Then:

    5 s level, the picture's drift measured
    for each size a = 20, 40, 80, 120, 160 counts (2% to 16% of the channel's half range):
        +a for 0.4 s, centre for 1.6 s, then -a for 0.4 s, centre for 1.6 s
    3 s level, then the usual gentle end.

HOLD (ch2 only) holds each request instead, to tell a head pan (the angle settles and stays
while held, then springs back) from a turn rate (the angle keeps growing):

    5 s level
    for each size a = 20, 40, 60, 80, 120 counts:
        +a held 2.0 s, centre 2.5 s, then -a held 2.0 s, centre 2.5 s
    3 s level, then the usual gentle end.

TURN uses ch2 (nebi: "yaw rate"), TURN 1 uses ch1 (nebi: "lateral"; Codex's driving composer:
steering). The other two drive channels stay at centre in every word, and the turn channel is
only ever at centre or at one of the planned offsets. Every robot-side stop of the standing
tests applies unchanged. This test only adds stops.
"""
from __future__ import annotations

import gc
import json
import math
import os
import signal
import socket
import statistics
import sys
import time
from pathlib import Path

from . import paired, paired_runtime, pilot, video_measure as vm
from .standing_nod import CENTRE, MODES, RANGE_NEUTRAL, Range, Stop, Watch, analyse, words
from .standing_video import Camera, VideoLink, spacing, span

NEUTRAL = RANGE_NEUTRAL       # level, as RANGE and the follow
SHIFTS = {1: 11, 2: 22}       # bit position of ch1 and ch2 in the heartbeat word
SIZES = (20, 40, 80, 120, 160)
PULSE, REST = .4, 1.6
CAMERA_WAIT, BASE, END, OFF = 15., 5., 3., 1.
PX_PER_DEG = 3.724            # picture shift per degree at 384x288 (standing video, 17:46)
QMIN = .3                     # picture match quality below this is no measurement
BLIND = .3                    # seconds without a good picture measurement
READY = 1.5                   # seconds of continuous good measurement before the base
RATE_SPAN = .15               # seconds over which the yaw rate is taken
TURNED = .5                   # degrees: a pulse that turned
GATE_TURN, GATE_RATE, GATE_AT, GATE_NET = 12., 3., .6, 25.
STOP_NET, STOP_PULSE, LATE_RATE, LATE_AT = 30., 15., 5., .8
FORWARD = .05                 # metres of distance counter beyond the base's rocking, in a pulse
STILL = .5                    # degrees: a pulse whose picture turned less than this did not turn
EGO = 2 + list(MODES).index("ego_active")   # column in Watch.modes
TURN_START = .3               # degrees from the pulse start: the picture has begun to turn
HOLD_SIZES = (20, 40, 60, 80, 120)
HOLD_AT = (.5, 1., 1.5, 2.)   # seconds into a hold at which the picture yaw is reported
RETURNED = 1.                 # degrees from the hold's starting heading: back after centring
EXTEND_SIZES = (160, 240, 320)    # HOLD continues with these only if every base hold was a position
EXTEND_PREDICT_MAX = 65.      # degrees: an extension size predicted beyond this is not sent
EXTEND_STOP = 70.             # degrees from the start heading, during the extension
EXTEND_OFF_FIT = .30          # an extension hold this far off the fit ends the extension
RAMP_PER_S = 200.             # counts a second the extension offset ramps up and down
RAMP_STEP = 4                 # extension offsets are multiples of this
POS_TOL_DEG, POS_TOL_FRAC, POS_RETURN = 1., .10, 1.5
HOLD_ALLOWED = tuple(range(RAMP_STEP, 321, RAMP_STEP))   # every ch2 offset HOLD may send


def position_like(at1, at2, back):
    """A hold whose yaw at 2.0 s matches 1.0 s and that came back after centring."""
    if at1 is None or at2 is None or back is None:
        return False
    return abs(at2 - at1) <= max(POS_TOL_DEG, POS_TOL_FRAC*abs(at2)) and abs(back) <= POS_RETURN


def fit_per_count(points):
    """Least squares through zero of (offset, degrees): degrees per count, or None."""
    den = sum(o*o for o, _ in points)
    return sum(o*y for o, y in points)/den if den else None


class Shape:
    """Timing and the extra limits of one variant. TURN: short pulses. HOLD: held requests."""

    def __init__(self, name, sizes, pulse, rest, gate_turn, gate_at, gate_net, stop_net,
                 stop_pulse, late_at, growth=None, extend=()):
        self.name, self.sizes, self.pulse, self.rest = name, sizes, pulse, rest
        self.gate_turn = gate_turn    # largest turn of any earlier pulse (from its own start)
        self.gate_at = gate_at        # seconds after centring at which the rate must be under GATE_RATE
        self.gate_net = gate_net      # degrees from the start heading
        self.stop_net = stop_net
        self.stop_pulse = stop_pulse  # degrees one pulse may turn from its own start, or None
        self.late_at = late_at        # seconds after centring: still faster than LATE_RATE stops
        self.growth = growth          # (deg/s, deg): at a hold's end, still growing that fast that far out stops
        self.extend = extend          # ramped sizes after the plan, only if every hold was a position


SHAPES = dict(
    TURN=Shape("TURN", SIZES, PULSE, REST, GATE_TURN, GATE_AT, GATE_NET, STOP_NET, STOP_PULSE, LATE_AT),
    HOLD=Shape("HOLD", HOLD_SIZES, 2., 2.5, None, 2., 30., 35., None, 2., growth=(5., 25.),
               extend=EXTEND_SIZES))


def pulse_plan(sizes=SIZES, pulse=PULSE, rest=REST):
    out = []
    for a in sizes:
        for sign in ("+", "-"):
            out += [(f"{sign}{a}", NEUTRAL, pulse), (f"rest {sign}{a}", NEUTRAL, rest)]
    return out


PLAN = ([("camera on", NEUTRAL, CAMERA_WAIT), ("base", NEUTRAL, BASE)] + pulse_plan()
        + [("end", NEUTRAL, END), ("camera off", NEUTRAL, OFF)])
OFFSETS = {name: int(name) for name, _, _ in PLAN if name[0] in "+-"}


def turn_words(media, channel, sizes=SIZES, allow_drive=False, gear=1):
    """The whole allowlist for one variant, built and audited before anything is sent.

    Keys are (pitch offset k, turn offset). Level and the keep-alive (k 4 and 3) may carry a
    planned turn offset; the gentle end (k 4 down to 0) only ever has the turn at centre.
    The standing words of the other tests are a subset (turn offset 0).
    """
    shifts = {**SHIFTS, 0: 0} if allow_drive else SHIFTS
    if channel not in shifts:
        raise Stop("Unknown turn channel")
    pitch = words(media, NEUTRAL, gear)           # audited standing words, k -4..4
    result = {(k, 0): pitch[k] for k in range(0, NEUTRAL+1)}
    for k in (NEUTRAL, NEUTRAL-1):
        for a in sizes:
            for off in (a, -a):
                fields = dict(ch3=CENTRE+k, nav_flag=gear)
                fields[f"ch{channel}"] = 1000+off
                word = media.RcHeartbeat(**fields).pack()
                base = (1000 | 1000 << 11 | 1000 << 22 | (CENTRE+k) << 33 | 31 << 39
                        | 16 << 45 | gear << 56)
                expected = base + (off << shifts[channel])
                if word != expected.to_bytes(8, "little"):
                    raise Stop("Unexpected standing turn format")
                hb = media.RcHeartbeat.unpack(word)
                others = [c for c in (0, 1, 2) if c != channel]
                if (any(getattr(hb, f"ch{c}") != 1000 for c in others)
                        or getattr(hb, f"ch{channel}") != 1000+off or hb.ch3 != CENTRE+k
                        or any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                                hb.jump_mode, hb.third_person_mode, hb.no_liveview, hb.max_speed))):
                    raise Stop("Unexpected standing turn format")
                result[(k, off)] = word
    if len(set(result.values())) != len(result):
        raise Stop("Unexpected standing turn format")
    for k in range(0, NEUTRAL+1):
        result[k] = result[(k, 0)]                # the link's own level requests on close
    return result


class Yaw:
    """Beni's yaw from its own pictures: picture-to-picture shifts added up. Right is positive.

    A missing or poor match is skipped and the angle held: one picture's motion is lost.
    Only a gap longer than BLIND without a good match is a break (what moved meanwhile is
    unknown); it is recorded when good matches resume, and blind() reports it meanwhile.
    Times are the Mac arrival times of the pictures.
    """

    def __init__(self, px_per_deg=PX_PER_DEG):
        self.k = px_per_deg
        self.series = []             # (t, yaw deg, vertical deg (down positive), expand px, quality)
        self.value = self.vertical = self.expand = 0.
        self.last_good = None
        self.good_since = None
        self.breaks = []             # Mac times good matches resumed after a gap longer than BLIND
        self.low = 0
        self.skipped = 0             # missing or poor matches held through
        self.records = 0

    def add(self, t, record):
        self.records += 1
        if record is None or record[3] < QMIN or abs(record[0]) > vm.WIDTH/4:
            self.low += record is not None
            self.skipped += 1
            return
        if self.last_good is not None and t - self.last_good > BLIND:
            self.breaks.append(t)
            self.good_since = None
        dx, dy, expand, q = record
        self.value -= dx / self.k     # the picture moving left is Beni turning right
        self.vertical += dy / self.k
        self.expand += expand
        self.last_good = t
        if self.good_since is None:
            self.good_since = t
        self.series.append((t, self.value, self.vertical, self.expand, q))

    def reset(self, now):
        """Zero at the start of the base. Earlier breaks no longer matter."""
        self.value = self.vertical = self.expand = 0.
        self.series = [(now, 0., 0., 0., 1.)] if self.last_good is not None else []
        self.breaks = []
        self.skipped = self.low = 0
        self.origin = now

    def blind(self, now):
        return self.last_good is None or now - self.last_good > BLIND

    def ready(self, now):
        return not self.blind(now) and self.good_since is not None and now - self.good_since >= READY

    def broken_since(self, t):
        return any(b >= t for b in self.breaks)

    def at(self, t):
        """Yaw of the newest picture that arrived at or before t."""
        value = None
        for row in reversed(self.series):
            if row[0] <= t:
                value = row[1]
                break
        return value

    def rate(self, span=RATE_SPAN):
        """Degrees per second over the newest span of pictures, or None."""
        if len(self.series) < 2:
            return None
        t1, y1 = self.series[-1][:2]
        for t0, y0, *_ in reversed(self.series[:-1]):
            if t1 - t0 >= span:
                return (y1 - y0) / (t1 - t0)
        return None


class Pulse:
    def __init__(self, name, offset, start, yaw0, odometer, vertical0, expand0):
        self.name, self.offset, self.start = name, offset, start
        self.yaw0, self.odometer0 = yaw0, odometer
        self.vertical0, self.expand0 = vertical0, expand0
        self.centred = None
        self.peak = 0.               # largest |turn| seen, signed
        self.rate_gate = None        # yaw rate GATE_AT s after centring
        self.rate_late = None        # yaw rate LATE_AT s after centring
        self.rate_end = None         # HOLD: yaw rate at the end of the hold
        self.back = None             # yaw from the pulse's start at the end of its rest
        self.farthest = yaw0         # yaw from the start heading farthest out, signed
        self.forward = False

    def turn(self, value):
        return value - self.yaw0


def odometer(watch):
    """Newest (trip, session) distance counters, metres."""
    for row in reversed(watch.rows):
        if row[9] is not None or row[10] is not None:
            return row[9], row[10]
    return None, None


def counted(a, b):
    """Largest increase of either distance counter from a to b."""
    changes = [y - x for x, y in zip(a, b) if x is not None and y is not None]
    return max(changes) if changes else None


class Turn(Range):
    """RANGE's level, keep-alive, stops and gentle end, with timed pulses on one channel.

    Status and the picture can end the sequence or skip the rest of it. They never repeat,
    enlarge or prolong a request.
    """

    def __init__(self, channel=2, sizes=None, shape="TURN"):
        super().__init__()
        self.channel = channel
        self.shape = SHAPES[shape]
        if shape == "HOLD" and channel != 2:
            raise Stop("HOLD is ch2 only")
        self.sizes = sizes or self.shape.sizes
        self.pulse, self.rest = self.shape.pulse, self.shape.rest
        extend = () if sizes else self.shape.extend
        self.plan = ([("camera on", NEUTRAL, CAMERA_WAIT), ("base", NEUTRAL, BASE)]
                     + pulse_plan(self.sizes, self.pulse, self.rest)
                     + [step for a in extend for sign in "+-" for step in (
                         (f"{sign}{a}", NEUTRAL, a/RAMP_PER_S + self.pulse),
                         (f"rest {sign}{a}", NEUTRAL, a/RAMP_PER_S + self.rest))]
                     + [("end", NEUTRAL, END), ("camera off", NEUTRAL, OFF)])
        self.offsets = {name: int(name) for name, _, _ in self.plan if name[0] in "+-"}
        self.extension = {f"{s}{a}" for a in extend for s in "+-"}
        self.extending = False        # inside the extension: its own yaw stop and gates
        self.allowed = HOLD_ALLOWED if extend else self.sizes   # ch2 offsets for the allowlist
        self.extension_end = None     # why the extension ended or was never run
        self.yaw = Yaw()
        self.pulses = []
        self.current = None
        self.base_start = self.base_end = None
        self.rocking = None          # metres per second the distance counters rose in the base
        self.drift = None            # picture yaw drift in the base, degrees per second
        self.finished_early = None
        self.watch = None
        self._last_phase = None

    @property
    def step(self):
        if self.phase in ("check", "settle", "done"):
            return self.phase
        return self.plan[self.index][0]

    def offset(self, now=None):
        """The turn channel's offset for this heartbeat: only inside a pulse, never otherwise.

        Extension holds ramp up at RAMP_PER_S and ramp down in their rest, in RAMP_STEP counts.
        """
        if self.phase in ("check", "settle", "done"):
            return 0
        name = self.plan[self.index][0]
        if name in self.extension:
            full = self.offsets[name]
            done = 0. if now is None or self.started is None else now - self.started
            size = min(abs(full), RAMP_STEP*int(RAMP_PER_S*done/RAMP_STEP) + RAMP_STEP)
            return int(math.copysign(size, full))
        if name.startswith("rest ") and name[5:] in self.extension:
            full = self.offsets[name[5:]]
            done = 0. if now is None or self.started is None else now - self.started
            size = max(0, abs(full) - RAMP_STEP*int(RAMP_PER_S*done/RAMP_STEP) - RAMP_STEP)
            return int(math.copysign(size, full)) if size else 0
        return self.offsets.get(name, 0)

    def request(self, now):
        k = super().request(now)
        if k is None:
            return None
        return (k, self.offset(now) if k in (NEUTRAL, NEUTRAL-1) else 0)

    def pulse_of(self, p):
        """Seconds this pulse holds its offset (TURN 1's second stage holds longer)."""
        return self.pulse

    def hold_points(self, pulses=None):
        """(offset, yaw at 1.0 s, yaw at 2.0 s, back after centring) of each finished hold."""
        out = []
        for p in pulses if pulses is not None else self.pulses:
            if p.centred is None or p.back is None:
                continue
            held = p.start + self.ramp(p)             # extension: the hold starts once ramped up
            a1, a2 = self.yaw.at(held + 1.), self.yaw.at(held + 2.)
            out.append((p.offset, None if a1 is None else a1 - p.yaw0,
                        None if a2 is None else a2 - p.yaw0, p.back))
        return out

    def _jump(self, now, name, text):
        self.index = [n for n, _, _ in self.plan].index(name)
        self.phase, self.started = name, now
        self.note(now, text)
        self.note(now, name)

    def finish(self, now, reason):
        """Skip the remaining pulses: centre at once, hold level for END, then the gentle end."""
        if self.finished_early is None:
            self.finished_early = reason
            self._jump(now, "end", "finishing early: " + reason)

    def gate(self, now):
        """Every condition for the next pulse. None when it may go."""
        if self.yaw.broken_since(self.base_start):
            return "picture measurement interrupted, turn limits unknown"
        if self.yaw.blind(now):
            return "picture measurement unavailable"
        shape = self.shape
        name = self.plan[self.index][0]
        if name in self.extension:
            return self.extension_gate(name)
        for p in self.pulses:
            if shape.gate_turn is not None and abs(p.peak) >= shape.gate_turn:
                return f"pulse {p.name} turned {abs(p.peak):.1f} deg"
            if abs(p.farthest) >= shape.gate_net:
                return f"pulse {p.name} reached {p.farthest:+.1f} deg from the start heading"
            if p.rate_gate is None or abs(p.rate_gate) >= GATE_RATE:
                return f"turn after pulse {p.name} did not stop within {shape.gate_at} s"
        if abs(self.yaw.value) >= shape.gate_net:
            return f"net turn {self.yaw.value:+.1f} deg"
        return None

    def ramp(self, p):
        return abs(p.offset)/RAMP_PER_S if p.name in self.extension else 0.

    def extension_gate(self, name):
        """The extension goes on only while every hold so far was a position on one line."""
        base = [p for p in self.pulses if p.name not in self.extension]
        if len(base) < 2*len(self.sizes):
            return "not every base hold ran"
        points = self.hold_points()
        if len(points) != len(self.pulses):
            return "a hold has no measurement"
        if not all(position_like(a1, a2, back) for _, a1, a2, back in points):
            return "a hold was not position-like"
        fit = fit_per_count([(o, a2) for o, _, a2, _ in points])
        if not fit:
            return "no fit"
        for p, (o, _, a2, _) in zip(self.pulses, points):
            if p.name in self.extension and abs(a2 - fit*o) > EXTEND_OFF_FIT*abs(fit*o):
                return f"hold {p.name} was {a2:+.1f} deg, off the fit by more than 30%"
        for p in self.pulses:
            if p.rate_gate is None or abs(p.rate_gate) >= GATE_RATE:
                return f"turn after hold {p.name} did not stop within {self.shape.gate_at} s"
        predicted = abs(fit*self.offsets[name])
        if predicted >= EXTEND_PREDICT_MAX:
            return f"{name} predicted {predicted:.0f} deg"
        if self.yaw.blind(self.started or 0.) or self.yaw.broken_since(self.base_start):
            return "picture measurement interrupted"
        if abs(self.yaw.value) > 3.:
            return f"not back at the start heading ({self.yaw.value:+.1f} deg)"
        self.extending = True
        return None

    def tick(self, now, watch):
        self.watch = watch
        if self.phase == "camera on":
            if self.yaw.ready(now):
                self.started = now - CAMERA_WAIT      # enough picture: on to the base
            elif now - self.started >= CAMERA_WAIT:
                self.stop(now, "No usable camera picture")
        before = self.phase
        super().tick(now, watch)
        if self.phase != before:
            self._entered(now, watch)
        if self.phase not in ("check", "settle", "done"):
            self._check(now, watch)

    def _entered(self, now, watch):
        name = self.phase
        if name == "base":
            self.base_start = now
            self.yaw.reset(now)
            self.base_odometer = odometer(watch)
        if self.base_start is not None and self.base_end is None and name != "base":
            self.base_end = now
            seconds = max(now - self.base_start, 1e-9)
            rise = counted(self.base_odometer, odometer(watch))
            self.rocking = max(0., rise) / seconds if rise is not None else None
            self.drift = self.yaw.value / seconds
        if self.current is not None and self.current.centred is not None and self.current.back is None \
                and (name in self.offsets or name in ("end", "camera off")):
            self.current.back = self.yaw.value - self.current.yaw0   # at the end of its rest
        if name in self.offsets:
            reason = self.gate(now)
            if reason:
                if name in self.extension:
                    self.extension_end = reason
                    self.finish(now, "extension ended: " + reason)
                else:
                    self.finish(now, reason)
                return
            self.current = Pulse(name, self.offsets[name], now, self.yaw.value, odometer(watch),
                                 self.yaw.vertical, self.yaw.expand)
            self.pulses.append(self.current)
        elif name.startswith("rest ") and self.current is not None:
            self.current.centred = now
        if name in ("end", "camera off"):
            self.current = None

    def _check(self, now, watch):
        """The extra stops of this test. Each centres the turn at once and ends gently."""
        yaw = self.yaw
        if self.base_start is None:
            return
        if self.offset(now) and yaw.blind(now):
            self.stop(now, "Picture measurement lost while turning")
            return
        shape = self.shape
        stop_net = EXTEND_STOP if self.extending else shape.stop_net
        if abs(yaw.value) > stop_net:
            self.stop(now, f"Net turn beyond {stop_net:.0f} degrees")
            return
        p = self.current
        if p is None:
            return
        turn = p.turn(yaw.value)
        if abs(turn) > abs(p.peak):
            p.peak = turn
        if abs(yaw.value) > abs(p.farthest):
            p.farthest = yaw.value
        if shape.stop_pulse is not None and abs(turn) > shape.stop_pulse:
            self.stop(now, f"One pulse turned beyond {shape.stop_pulse:.0f} degrees")
            return
        if (shape.growth and p.centred is None and p.rate_end is None
                and now - p.start >= self.ramp(p) + self.pulse_of(p) - .05):
            p.rate_end = yaw.rate()
            fast, far = shape.growth
            if self.extending:
                far = EXTEND_PREDICT_MAX      # a bigger, slower head move is expected here
            if (p.rate_end is not None and abs(yaw.value) > far and abs(p.rate_end) > fast
                    and p.rate_end * yaw.value > 0):
                self.stop(now, f"Still turning {p.rate_end:+.1f} deg/s beyond {far:.0f} degrees"
                               " at the end of a hold")
                return
        if p.centred is not None:
            if p.rate_gate is None and now - p.centred >= shape.gate_at:
                p.rate_gate = yaw.rate()
            if p.rate_late is None and now - p.centred >= shape.late_at:
                p.rate_late = yaw.rate()
                if p.rate_late is not None and abs(p.rate_late) > LATE_RATE:
                    self.stop(now, f"Still turning {p.rate_late:+.1f} deg/s {shape.late_at} s after centring")
                    return
        window = now - p.start
        if window <= self.pulse_of(p) + LATE_AT:
            rise = counted(p.odometer0, odometer(watch))
            allowance = FORWARD + (self.rocking or 0.) * window
            if rise is not None and rise > allowance and abs(turn) < STILL:
                p.forward = True
                self.stop(now, "Beni moved instead of turning")


# ---- after the run ------------------------------------------------------------------------

def pulse_table(trial, watch, link):
    rows_all = watch.rows
    out = []
    series = trial.yaw.series
    for p in trial.pulses:
        end = (p.centred + trial.rest + trial.ramp(p) if p.centred is not None
               else p.start + 2*trial.ramp(p) + trial.pulse + trial.rest)
        pics = [s for s in series if p.start <= s[0] <= end]
        turns = [(t - p.start, y - p.yaw0) for t, y, *_ in pics]
        rates = []
        for i, (t1, y1) in enumerate(turns):
            for t0, y0 in reversed(turns[:i]):
                if t1 - t0 >= RATE_SPAN:
                    rates.append((y1 - y0) / (t1 - t0))
                    break
        began = next((t for t, y in turns if abs(y) >= TURN_START), None)
        stopped = None
        if p.centred is not None:
            for i, (t1, y1) in enumerate(turns):
                if t1 < p.centred - p.start:
                    continue
                later = [y for t, y in turns if t1 <= t <= t1 + RATE_SPAN]
                if len(later) >= 3 and max(later) - min(later) < GATE_RATE * RATE_SPAN:
                    stopped = round(t1 - (p.centred - p.start), 3)
                    break
        rows = [r for r in rows_all if p.start <= r[0] <= end]
        sent = [t for t, key in link.log if isinstance(key, tuple) and key[1] == p.offset
                and p.start - .05 <= t <= end]
        final = turns[-1][1] if turns else None
        vertical = [s[2] - p.vertical0 for s in pics]
        expand = [s[3] - p.expand0 for s in pics]
        speed = [r[4] for r in rows if r[4] is not None]
        gimbal = [wrap(r[7]-rows[0][7]) for r in rows if r[7] is not None and rows[0][7] is not None]
        trip0, trip1 = odometer_at(rows_all, p.start), odometer_at(rows_all, end)
        returned = None
        if p.centred is not None:
            returned = next((t - (p.centred - p.start) for t, y in turns
                             if t >= p.centred - p.start and abs(y) <= RETURNED), None)
        held = {}
        if trial.shape.name == "HOLD":
            for at in HOLD_AT:
                at_t = p.start + trial.ramp(p) + at
                value = trial.yaw.at(at_t)
                held[str(at)] = round(value - p.yaw0, 2) if value is not None and at_t <= (
                    p.centred or end) + 1e-6 else None
        seconds = max(end - p.start, 0.)
        out.append(dict(
            pulse=p.name, offset=p.offset, channel=f"ch{trial.channel}",
            words_sent=len(sent), first_word_ms=round((sent[0]-trial.began)*1000) if sent else None,
            turn_deg=round(final, 2) if final is not None else None,
            peak_turn_deg=round(p.peak, 2),
            peak_rate_deg_s=round(max(rates, key=abs), 1) if rates else None,
            delay_ms=round(began*1000) if began is not None else None,
            stop_after_centring_ms=round(stopped*1000) if stopped is not None else None,
            rate_at_gate_deg_s=round(p.rate_gate, 2) if p.rate_gate is not None else None,
            rate_late_deg_s=round(p.rate_late, 2) if p.rate_late is not None else None,
            pictures=len(pics),
            quality=round(statistics.median(s[4] for s in pics), 3) if pics else None,
            vertical_shift_deg=span([round(v, 2) for v in vertical]),
            expand_px=round(expand[-1], 2) if expand else None,
            pitch_deg=span([r[5]/10 if r[5] is not None else None for r in rows]),
            roll_deg=span([r[6]/10 if r[6] is not None else None for r in rows]),
            speed_cm_s=span(speed), height=span([r[8] for r in rows]),
            state=sorted({r[3] for r in rows if r[3] is not None}),
            ego_active=sorted({m[EGO] for m in watch.modes if p.start <= m[0] <= end}),
            gimbal_change_tenths=gimbal[-1] if len(gimbal) >= 2 else None,
            gimbal_extreme_tenths=max(gimbal, key=abs) if gimbal else None,
            odometer_change_mm=[round(1000*(b-a)) if a is not None and b is not None else None
                                for a, b in zip(trip0, trip1)],
            rocking_allowance_mm=round(1000*(trial.rocking or 0.)*seconds),
            yaw_during_hold_deg=held or None,
            farthest_from_start_deg=round(p.farthest, 2),
            rate_end_of_hold_deg_s=round(p.rate_end, 2) if p.rate_end is not None else None,
            return_within_1deg_ms=round(returned*1000) if returned is not None else None,
            forward_flag=bool(p.forward or (final is not None and abs(final) < STILL
                                            and expand and abs(expand[-1]) > 1.5)
                              or (speed and len(speed) >= 3 and (min(speed) >= 5 or max(speed) <= -5)))))
    return out


def wrap(tenths):
    """A heading change in tenths of a degree, across the +-180 wrap."""
    return (tenths + 1800) % 3600 - 1800


def odometer_at(rows, t):
    for r in reversed(rows):
        if r[0] <= t:
            return r[9], r[10]
    return (rows[0][9], rows[0][10]) if rows else (None, None)


def summary(trial, table):
    turned = [row for row in table if row["peak_turn_deg"] is not None and abs(row["peak_turn_deg"]) >= TURNED]
    fit = None
    points = [(row["offset"], row["peak_rate_deg_s"]) for row in table if row["peak_rate_deg_s"] is not None]
    if len(points) >= 3 and len({o for o, _ in points}) >= 2:
        try:
            line = statistics.linear_regression([o for o, _ in points], [r for _, r in points])
            fit = dict(deg_s_per_count=round(line.slope, 4), intercept_deg_s=round(line.intercept, 2),
                       points=points)
        except statistics.StatisticsError:
            fit = None
    symmetry = {}
    for a in trial.sizes:
        plus = next((r for r in table if r["offset"] == a), None)
        minus = next((r for r in table if r["offset"] == -a), None)
        if plus and minus and plus["peak_turn_deg"] and minus["peak_turn_deg"]:
            symmetry[str(a)] = dict(plus_deg=plus["peak_turn_deg"], minus_deg=minus["peak_turn_deg"],
                                    ratio=round(abs(plus["peak_turn_deg"]/minus["peak_turn_deg"]), 2))
    return dict(
        channel=f"ch{trial.channel}", variant=trial.shape.name,
        smallest_offset_that_turned=min((abs(r["offset"]) for r in turned), default=None),
        positive_offset_turns=("right" if any(r["offset"] > 0 and r["peak_turn_deg"] > 0 for r in turned)
                               else "left" if any(r["offset"] > 0 and r["peak_turn_deg"] < 0 for r in turned)
                               else None),
        rate_fit=fit, symmetry=symmetry,
        net_yaw_end_deg=round(trial.yaw.value, 2),
        base_drift_deg_s=round(trial.drift, 3) if trial.drift is not None else None,
        base_rocking_m_s=round(trial.rocking, 4) if trial.rocking is not None else None,
        picture_breaks=len(trial.yaw.breaks), low_quality=trial.yaw.low,
        matches_skipped=trial.yaw.skipped,
        forward_motion_flag=any(r["forward_flag"] for r in table),
        finished_early=trial.finished_early)


LOOK_CALIBRATION = "look-calibration.json"


def calibrate(trial, table, report_name, clock=time.time):
    """HOLD's answer for HEADLOOK: is ch2 a head angle (position) or a turn rate, and its numbers."""
    points = trial.hold_points()
    if len(points) < 2:
        return None
    # A position is a hold that stops growing (2.0 s matches 1.0 s). One slow return after
    # centring (the body settling) does not make ch2 a rate: three quarters of the holds decide.
    # A rate doubles from 1 s to 2 s, however small; a position barely moves.
    steady = [a1 is not None and a2 is not None and abs(a2 - a1) <= max(POS_TOL_DEG, POS_TOL_FRAC*abs(a2))
              and abs(a2 - a1) <= .3 + .25*abs(a2) for _, a1, a2, _ in points]
    position = sum(steady) >= max(2, math.ceil(.75*len(points)))
    reach = max((abs(a2) for _, _, a2, _ in points if a2 is not None), default=0.)
    good = [(o, a2) for o, a1, a2, back in points if a2 is not None]
    fit = fit_per_count(good)
    plus = fit_per_count([(o, y) for o, y in good if o > 0])
    minus = fit_per_count([(o, y) for o, y in good if o < 0])
    verified = [abs(o) for o, a1, a2, back in points if position_like(a1, a2, back)]
    t63 = []
    for p, (o, a1, a2, back) in zip([p for p in trial.pulses if p.centred is not None and p.back is not None], points):
        if a2 is None or abs(a2) < 1.:
            continue
        for t, y, *_ in trial.yaw.series:
            if p.start <= t <= p.centred and abs(y - p.yaw0) >= .63*abs(a2):
                t63.append(t - p.start)
                break
    delays = [r["delay_ms"]/1000 for r in table if r.get("delay_ms") is not None]
    return dict(
        behaviour="position" if position else "rate", channel=trial.channel,
        deg_per_count=round(abs(fit), 4) if fit else None,
        deg_per_count_plus=round(plus, 4) if plus else None,
        deg_per_count_minus=round(minus, 4) if minus else None,
        sign=(1 if fit > 0 else -1) if fit else None,
        largest_verified_offset=max(verified, default=0),
        range_deg=round(reach, 1),       # the largest held angle seen: ch2's honest reach
        saturating=saturates(good),
        holds=[dict(offset=o, at_1s=None if a1 is None else round(a1, 2),
                    at_2s=None if a2 is None else round(a2, 2), back=round(back, 2),
                    position_like=position_like(a1, a2, back)) for o, a1, a2, back in points],
        delay_s=round(statistics.median(delays), 3) if delays else None,
        t63_s=round(statistics.median(t63), 3) if t63 else None,
        extension_end=trial.extension_end, finished_early=trial.finished_early,
        time=clock(), date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), report=report_name)


def saturates(points):
    """Degrees per count at the largest size under 60% of that at the smallest: an end stop."""
    sizes = sorted({abs(o) for o, _ in points})
    if len(sizes) < 2:
        return False

    def per(a):
        vals = [abs(y)/a for o, y in points if abs(o) == a]
        return sum(vals)/len(vals)
    return per(sizes[-1]) < .6*per(sizes[0])


CAL_STORE = Path.home() / "Library" / "Application Support" / "Beni" / "calibration"


def calibration_path(folder, name):
    """Where a calibration is read: the lasting store (kept across run copies, never expires),
    else the reports folder (no test sequences before every run)."""
    stored = CAL_STORE / name
    return stored if stored.is_file() else Path(folder) / name


def write_calibration(folder, name, data):
    """Replace one calibration file whole (never a half-written one), here and in the store."""
    for place in (Path(folder), CAL_STORE):
        try:
            place.mkdir(parents=True, exist_ok=True)
            tmp = place / (name + ".tmp")
            with open(tmp, "w", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                json.dump(data, out, allow_nan=False, indent=1)
            os.replace(tmp, place / name)
        except OSError:
            if place == Path(folder):
                raise


def snapshots(raw_path, trial, folder, stamp):
    """Grey pictures at the end of the base and after the largest pulse each way."""
    wanted = {}
    if trial.base_end is not None:
        wanted["start"] = trial.base_end - .05
    for sign, label in ((1, "largest-plus"), (-1, "largest-minus")):
        done = [p for p in trial.pulses if (p.offset > 0) == (sign > 0) and p.centred is not None]
        if done:
            biggest = max(done, key=lambda p: abs(p.offset))
            # HOLD: the end of the largest hold. TURN: after its rest, as before.
            wanted[label] = biggest.centred - .1 if trial.shape.name == "HOLD" else biggest.centred + trial.rest - .1
    near = {}
    for t, luma in vm.iter_luma(raw_path, keep=lambda t: any(abs(t-w) < .5 for w in wanted.values())):
        for label, at in wanted.items():
            if label not in near or abs(t-at) < abs(near[label][0]-at):
                near[label] = (t, luma)
    kept = {}
    for label, (t, luma) in near.items():
        name = f"Beni-{trial.shape.name.lower()}-{stamp}-{label}.jpg"
        try:
            with open(folder / name, "xb", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                out.write(vm.jpeg(luma))
            kept[label] = dict(file=name, ms=round((t-trial.began)*1000))
        except (OSError, ValueError) as exc:
            kept[label] = dict(error=type(exc).__name__)
    return kept


def session(robot, identity, runtime, trial, watch, report, camera, clock=time.monotonic,
            keys=sys.stdin, channel=2, sizes=SIZES, frames=None):
    import select

    link = None
    last = None
    loop = []
    try:
        link = VideoLink(robot.send, identity, watch, *runtime, camera)
        link.frames = frames if frames is not None else turn_words(runtime[1], channel, sizes,
                                                                   allow_drive=channel == 0)
        report["_link"] = link
        while trial.phase != "done":
            ready, _, _ = select.select([robot, keys], [], [], .003)
            now = clock()
            work = time.perf_counter()
            if keys in ready:
                keys.readline()
                if trial.phase == "check":
                    raise Stop("Stopped in Terminal")
                trial.stop(now, "Stopped in Terminal")
            if robot in ready:
                link.receive(robot.recv(65535), now)
            camera.poll()                 # newest picture shifts before the stops are checked
            link.update(trial, clock())
            camera.poll()
            loop.append(time.perf_counter()-work)
            if trial.phase != last:
                last = trial.phase
                print(f"  {trial.step}", flush=True)
    finally:
        if loop:
            loop.sort()
            report["loop_work_ms"] = dict(median=round(statistics.median(loop)*1000, 3),
                                          p95=round(loop[int(.95*(len(loop)-1))]*1000, 3),
                                          max=round(loop[-1]*1000, 3))
        if link:
            try:
                link.close()
            finally:
                report["sent"] = {str(k): v for k, v in sorted(link.sent.items(), key=str)}
                report["authenticated"] = link.authenticated


def print_summary(report):
    print()
    s = report.get("turn_summary") or {}
    print("Result:", report.get("result"), " Channel:", report.get("channel"))
    if s.get("finished_early"):
        print("Finished early:", s["finished_early"])
    print(f"{'pulse':>6} {'turn':>7} {'peak':>7} {'rate':>7} {'delay':>6} {'stop':>6} {'q':>5}"
          f" {'vert':>11} {'expand':>6} {'odo mm':>11} {'fwd':>4}")
    for r in report.get("pulses", []):
        def f(v, fmt):
            return format(v, fmt) if v is not None else "-"
        vert = r["vertical_shift_deg"]
        print(f"{r['pulse']:>6} {f(r['turn_deg'], '+7.2f')} {f(r['peak_turn_deg'], '+7.2f')}"
              f" {f(r['peak_rate_deg_s'], '+7.1f')} {f(r['delay_ms'], '6d')} {f(r['stop_after_centring_ms'], '6d')}"
              f" {f(r['quality'], '5.2f')} {(str(vert['min'])+'..'+str(vert['max'])) if vert else '-':>11}"
              f" {f(r['expand_px'], '+6.2f')} {str(r['odometer_change_mm']):>11} {'YES' if r['forward_flag'] else '':>4}")
        print(f"        pitch {r['pitch_deg']} roll {r['roll_deg']} speed {r['speed_cm_s']} height {r['height']}"
              f" state {r['state']} ego {r['ego_active']} gimbal change {r['gimbal_change_tenths']}")
    print(f"Smallest offset that turned: {s.get('smallest_offset_that_turned')}."
          f" Positive offset turns Beni {s.get('positive_offset_turns')}.")
    print(f"Yaw rate per count: {s.get('rate_fit')}")
    print(f"Left/right symmetry: {s.get('symmetry')}")
    print(f"Net yaw at the end {s.get('net_yaw_end_deg')} deg. Base drift {s.get('base_drift_deg_s')} deg/s,"
          f" distance counters rose {s.get('base_rocking_m_s')} m/s while level.")
    print(f"Picture breaks {s.get('picture_breaks')}, poor matches {s.get('low_quality')},"
          f" matches skipped and held {s.get('matches_skipped')}."
          f" Forward/back motion flagged: {s.get('forward_motion_flag')}.")
    print(f"Heartbeats {report.get('heartbeats')}. Pictures {report.get('pictures_per_s')}/s."
          f" Live decoder {report.get('decoder')}. Loop work {report.get('loop_work_ms')}.")
    print(f"Pictures kept {report.get('snapshots')}")
    for key, value in report.get("travel", {}).items():
        print(f"  {key} distance counter net {value['net_mm']:+.0f} mm")


def parse(answer):
    """TURN (ch2) or TURN 1 (ch1). Anything else cancels."""
    parts = answer.strip().upper().split()
    if parts == ["TURN"] or parts == ["TURN", "2"]:
        return 2
    if parts == ["TURN", "1"]:
        return 1
    raise Stop("Cancelled")


def run(folder, channel=None, shape="TURN", gear=1, answer=None):
    """channel None: ask. The Beni console passes the channel already typed (HOLD: ch2).
    gear: the speed gear in every word (CALIBRATE runs TURN 1 in each). answer: skip the prompt."""
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   Turn on the spot from the Mac   •   Supervised test")
    print()
    print("Does a standing Beni turn on the spot for a short request, and how much?")
    print("The Mac takes a standing Beni, holds it level and measures its turn from its own camera.")
    print("Then short nudges, 0.4 s each, left and right alternately, getting larger:")
    print("2%, 4%, 8%, 12% and 16% of the stick. About 35 seconds. Mac only. No headset.")
    print("It stops early by itself if Beni turns more than 12 degrees on one nudge, keeps turning,")
    print("ends up more than 25 degrees round, moves instead of turning, or the picture is lost.")
    print()
    print("TURN   nudges on ch2 (labelled yaw rate).    TURN 1   nudges on ch1 (Codex's steering).")
    print()
    print("Beni on a clear, level, hard floor, two metres free on every side, tape by each wheel.")
    print("Something with texture in front of the camera (not a blank wall).")
    print("In Pilot: Camera Manual, separate steering, low gear, default height. Stand Beni up,")
    print("let it settle level, then close Pilot fully. Keep the phone in your hand.")
    print("Join only the Mac to Beni Wi-Fi. Close Beni Look, Beni Pan and Beni Nod.")
    print("The Mac never asks Beni to stand, fold, drive forward or back, jump or change height.")
    print("Return here stops: the turn is centred at once, then level, then the Mac lets go.")
    if shape == "HOLD":
        print()
        print("HOLD (ch2): each request is held 2 s, then centred 2.5 s: 2%, 4%, 6%, 8% and 12%,")
        print("right then left. About a minute. Is it a head pan (turns, stays while held, springs")
        print("back) or a turn rate (keeps turning while held)? It stops by itself beyond 35 degrees.")
        channel = 2
    if channel == 1 and shape == "TURN":
        shape = "TURN1"
    if shape == "TURN1":
        print()
        print("TURN 1 (ch1): 0.4 s nudges right then left, 2 s still after each, getting larger up to")
        print("80% of the stick, only while each came back clean; it stops before 75 deg/s. About a minute.")
        print("This one turns Beni quickly, up to about a quarter turn a nudge: two metres clear all round.")
        channel = 1
    if channel is None:
        channel = parse(input("\nType TURN or TURN 1 when Beni is standing with Pilot closed, "
                              "or Return to cancel > "))
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    if shape == "TURN1":
        from .standing_turnrate import TurnRate
        trial = TurnRate(fallback=answer == "CALIBRATE")
    else:
        trial = Turn(channel, shape=shape)
    frames = turn_words(runtime[1], channel, trial.allowed, gear=gear)
    identity = paired.load_pair(pilot.PROFILE)
    watch = Watch()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    prefix = f"Beni-{shape.lower()}{'' if gear == 1 else f'-g{gear}'}-{stamp}"
    raw_path = folder / f"{prefix}.hevcraw"
    recorder = vm.RawRecorder(raw_path)
    decoder = vm.LiveDecoder(folder / f"{prefix}-decoder.log", on_shift=trial.yaw.add)
    camera = Camera(recorder, decoder, runtime[1].F_MORE)
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope="standing turn pulses" if shape in ("TURN", "TURN1") else "standing held turn requests",
                  variant=shape, channel=f"ch{channel}", complete=False, gear=gear,
                  plan=[[n, k, s] for n, k, s in trial.plan], offsets=trial.offsets,
                  limits=dict(gate_turn_deg=trial.shape.gate_turn, gate_rate_deg_s=GATE_RATE,
                              gate_at_s=trial.shape.gate_at, gate_net_deg=trial.shape.gate_net,
                              stop_net_deg=trial.shape.stop_net, stop_pulse_deg=trial.shape.stop_pulse,
                              late_rate_deg_s=LATE_RATE, late_at_s=trial.shape.late_at,
                              growth_stop=trial.shape.growth, blind_s=BLIND,
                              forward_m=FORWARD, px_per_deg=PX_PER_DEG, quality_min=QMIN))
    gc.collect()
    gc.freeze()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            try:
                session(robot, identity, runtime, trial, watch, report, camera, channel=channel,
                        sizes=trial.allowed, frames=frames)
                report["result"] = trial.reason or "sequence complete"
            except (KeyboardInterrupt, Exception) as exc:
                report["result"] = str(exc) if isinstance(exc, Stop) else type(exc).__name__
                raise
            finally:
                end = time.monotonic()
                link = report.pop("_link", None)
                report["complete"] = bool(trial.complete and not trial.reason
                                          and report.get("result") == "sequence complete")
                report["events_ms"] = trial.events
                report.update(analyse(watch, trial, False))
                report["dither_toggles"] = trial.toggles
                if link is not None:
                    table = pulse_table(trial, watch, link)
                    report["pulses"] = table
                    report["turn_summary"] = summary(trial, table)
                    report["heartbeats"] = spacing([t for t, _ in link.log])
                    seconds = max(end - (trial.began or end), 1e-9)
                    report["pictures_per_s"] = round(len(camera.pictures)/seconds, 1)
                    report["yaw_columns"] = ["ms", "yaw_deg", "vertical_deg", "expand_px", "quality"]
                    report["yaw"] = [[round((t-trial.began)*1000), round(y, 3), round(v, 3), round(e, 2),
                                      round(q, 3)] for t, y, v, e, q in trial.yaw.series]
                recorder.close()
                decoder.close()
                report["decoder"] = dict(decoder.counts, events=decoder.events)
                report["raw"] = dict(file=raw_path.name, units=recorder.units, bytes=recorder.bytes)
                if link is not None and trial.began is not None:
                    try:
                        report["snapshots"] = snapshots(raw_path, trial, folder, stamp)
                    except Exception as exc:          # the report is still written
                        report["snapshots"] = dict(error=type(exc).__name__)
                path = folder / f"{prefix}.json"
                if shape == "TURN1" and link is not None:
                    from . import standing_turnrate as tr
                    try:
                        cal = tr.calibrate(trial, report.get("pulses", []), path.name)
                        report["turn_calibration"] = cal
                        cal["gear"] = gear
                        cal["gimbal_filled_samples"] = getattr(trial, "filled", 0)
                        if cal["usable"]:
                            write_calibration(folder, tr.calibration_name(gear), cal)
                            print(f"Wrote {tr.calibration_name(gear)}: verified to {cal['verified_cap']} counts,"
                                  f" {cal['top_deg_s']} deg/s there; dead zone {cal['dead_zone_counts']}.")
                        else:
                            print("No turn calibration written: fewer than two sizes clean both ways.")
                    except Exception as exc:          # the report is still written
                        report["turn_calibration"] = dict(error=type(exc).__name__)
                if shape == "HOLD" and link is not None:
                    try:
                        cal = calibrate(trial, report.get("pulses", []), path.name)
                        report["look_calibration"] = cal
                        if cal:
                            write_calibration(folder, LOOK_CALIBRATION, cal)
                            print(f"Wrote {LOOK_CALIBRATION}: {cal['behaviour']},"
                                  f" {cal['deg_per_count']} deg per count, sign {cal['sign']},"
                                  f" verified to {cal['largest_verified_offset']} counts.")
                    except Exception as exc:          # the report is still written
                        report["look_calibration"] = dict(error=type(exc).__name__)
                with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                    json.dump(report, out, allow_nan=False, default=str)
                print_summary(report)
                print(f"Saved {path.name}. Check by sight what Beni actually did.")
    finally:
        gc.unfreeze()
        recorder.close()
        decoder.close()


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
