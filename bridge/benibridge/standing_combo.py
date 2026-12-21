"""COMBO: head look with Beni's head pan (fine, fast) and the wheels (coarse) together.

Combines the head pan with Beni's full body turn. HEADLOOK's default when the wheels and a head pan are both available:

  * Fine, ch2: the head pan covers the difference between the head's yaw and where Beni's body
    is pointing, within its measured range (about +-8 deg, HOLD 20:48: 20 -> 3.9, 40 -> 5.0,
    60 -> 8.0 deg; never beyond the verified offset), through that monotone table, slewed.
  * Coarse, ch1: the wheels turn the body so that the pan returns to centre: rate = the head's own
    turn rate (feed-forward) + KP x the body's error, through TURN 1's curve and verified cap,
    with the wheel rise limit and immediate decreases. They start beyond 3 deg of body error (or
    when the head alone turns faster than the dead-zone rate) and stop inside 1 deg.
  * Prediction: the picture's yaw, less the pan it showed, plus the wheel turn requested since
    (the turn model), is the body; the pan's own model is its offset, 0.24 s late.

Every existing stop applies: the wheels centre on a blind picture (0.3 s), a lost pose or any stop;
the pan goes back to centre within its slew on a lost pose and at once on a stop. One audited word
carries both channels; ch0 is 1000 in every word.
"""
from __future__ import annotations

import math

from .standing_look import (CENTRE, PERIOD, PICTURE_AGE, SHIFTS, Calibration, Stop, TurnControl,
                            words)

PAN_STEP = 2
PAN_SLEW = 6                  # counts a heartbeat, either way (as PAN)
PAN_LAG = .24                 # s, the pan's own response once the picture lag is taken out
HOLD_TABLE = ((20, 3.9), (40, 5.0), (60, 8.0))   # HOLD 20:48, the mean of right and left
WHEEL_START = .75             # of the pan's range: the wheels start once the body error passes this
WHEEL_STOP = 1.               # degrees: and stop inside this, the pan back near centre
TRIM_DEG, TRIM_S = 2., 1.     # body error beyond this with the head still this long: wheels trim it
STOP_HOLD = 0.                # s settled (error inside WHEEL_STOP, head still) before the wheels stop
WHEEL_SMOOTH = .2             # s: the wheels' low-pass on the head yaw
RAMP_FROM = .5                # of the start error: the wheel rate grows from the lowest one here


class PanTable:
    """ch2 as a head angle from a measured, monotone (counts, degrees) table."""

    def __init__(self, table=HOLD_TABLE, sign=1, max_counts=None, lag=PAN_LAG, slew=PAN_SLEW,
                 source="HOLD 20:48 defaults"):
        pts = sorted((int(c), abs(float(d))) for c, d in table if c > 0)
        if not pts:
            raise ValueError("empty pan table")
        mono = []
        for c, d in pts:
            mono.append((c, max(d, mono[-1][1] if mono else 0.)))
        top = max(c for c, _ in mono)
        self.max_counts = PAN_STEP*(min(top, max_counts or top)//PAN_STEP)
        self.table = [(0, 0.)] + [(c, d) for c, d in mono if c <= self.max_counts]
        if sign not in (1, -1) or not 1 <= slew <= 20:
            raise ValueError("pan sign or slew")
        self.sign, self.lag, self.slew, self.source = sign, lag, slew, source

    @property
    def range_deg(self):
        return self.table[-1][1]

    def angle(self, offset):
        a = min(abs(offset), self.max_counts)
        for (c0, d0), (c1, d1) in zip(self.table, self.table[1:]):
            if a <= c1:
                d = d0 + (d1 - d0)*(a - c0)/max(c1 - c0, 1e-9)
                return self.sign*math.copysign(d, offset) if offset else 0.
        return self.sign*math.copysign(self.range_deg, offset)

    def counts(self, angle):
        """The allowed offset for a head angle, right positive, never past the verified one."""
        want = min(abs(angle), self.range_deg)
        n = 0.
        for (c0, d0), (c1, d1) in zip(self.table, self.table[1:]):
            if want <= d1:
                n = c0 + (c1 - c0)*(want - d0)/max(d1 - d0, 1e-9)
                break
        size = min(self.max_counts, PAN_STEP*round(n/PAN_STEP))
        return int(self.sign*math.copysign(size, angle)) if size else 0

    def offsets(self):
        return (0,) + tuple(s for m in range(PAN_STEP, self.max_counts+1, PAN_STEP) for s in (m, -m))

    def as_dict(self):
        return dict(table=self.table, sign=self.sign, max_counts=self.max_counts,
                    range_deg=self.range_deg, lag=self.lag, slew=self.slew, source=self.source)


def pan_table(folder, now=None):
    """The pan table from HOLD's look-calibration.json (fresh), else the 20:48 numbers."""
    import json
    import time
    from pathlib import Path
    from .standing_look import CAL_AGE, LOOK_CALIBRATION
    now = time.time() if now is None else now
    try:
        from .standing_turn import calibration_path
        data = json.loads(calibration_path(folder, LOOK_CALIBRATION).read_text())
        if not 0 <= now - float(data["time"]) <= CAL_AGE:
            raise ValueError("old")
        holds = [h for h in data["holds"] if h.get("at_2s") is not None]
        sign = int(data["sign"])
        verified = int(data["largest_verified_offset"])
        sizes = sorted({abs(h["offset"]) for h in holds if abs(h["offset"]) <= verified})
        table = [(a, sum(abs(h["at_2s"]) for h in holds if abs(h["offset"]) == a)
                  / sum(1 for h in holds if abs(h["offset"]) == a)) for a in sizes]
        return PanTable(table, sign, verified, source=data.get("report", LOOK_CALIBRATION))
    except (OSError, ValueError, KeyError, TypeError, ZeroDivisionError):
        return PanTable()


class ComboWords:
    """Audited words keyed (k, (ch1, ch2)), built on first use from range rules; ch0 always 1000.

    A plain k or (k, 0) is the turn and pan at centre (the link's level requests on close)."""

    def __init__(self, media, ch1_offsets, ch2_offsets, steps):
        self.media, self.steps = media, steps
        self.ch1, self.ch2 = frozenset(ch1_offsets), frozenset(ch2_offsets)
        self.pitch = words(media, steps)
        self.cache = {}
        for a in (max(self.ch1), min(self.ch1)):          # the extremes audited before anything
            for b in (max(self.ch2), min(self.ch2)):
                self[(0, (a, b))]

    def _key(self, key):
        if isinstance(key, int):
            return key, (0, 0)
        k, off = key
        return k, ((0, 0) if off == 0 else tuple(off))

    def __getitem__(self, key):
        k, (a, b) = self._key(key)
        if (k, a, b) in self.cache:
            return self.cache[(k, a, b)]
        if not -self.steps <= k <= self.steps or a not in self.ch1 or b not in self.ch2:
            raise Stop("Unexpected standing look format")
        if not a and not b:
            word = self.pitch[k]
        else:
            word = self.media.RcHeartbeat(ch3=CENTRE+k, nav_flag=1, ch1=1000+a, ch2=1000+b).pack()
            base = (1000 | 1000 << 11 | 1000 << 22 | (CENTRE+k) << 33 | 31 << 39 | 16 << 45 | 1 << 56)
            if word != (base + (a << SHIFTS[1]) + (b << SHIFTS[2])).to_bytes(8, "little"):
                raise Stop("Unexpected standing look format")
            hb = self.media.RcHeartbeat.unpack(word)
            if (hb.ch0 != 1000 or hb.ch1 != 1000+a or hb.ch2 != 1000+b or hb.ch3 != CENTRE+k
                    or any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                            hb.jump_mode, hb.third_person_mode, hb.no_liveview, hb.max_speed))):
                raise Stop("Unexpected standing look format")
        self.cache[(k, a, b)] = word
        return word

    def get(self, key, default=None):
        try:
            return self[key]
        except Stop:
            return default

    def items(self):
        return [((k, (a, b)), w) for (k, a, b), w in self.cache.items()]

    def __iter__(self):
        return iter([(k, (a, b)) for k, a, b in self.cache])


class BodyWheels(TurnControl):
    """TurnControl on the body's error: the camera yaw less the pan it showed."""

    def __init__(self, cal, pan, enabled, kp, rate_max):
        super().__init__(cal, enabled, kp, rate_max)
        self.pan = pan
        # A glance the pan can cover uses no wheels: they start once the body error passes 3/4 of
        # the pan's range (6 deg of 8), then run until the pan is back within 1 deg of centre.
        self.start_deg, self.stop_deg = max(3., WHEEL_START*pan.table.range_deg), WHEEL_STOP
        # A look held off centre (or a body that coasted past) is trimmed after a second still,
        # so the pan ends near centre with room for the next glance.
        self.trim = (TRIM_DEG, TRIM_S)
        # 21:28: 44 wheel starts a minute. The wheels now keep rolling at their lowest rate while the
        # body is still behind, stop only after the body is settled for STOP_HOLD, and their rate
        # grows smoothly from the lowest one as the error passes the start, never in one jump.
        self.stop_hold, self.floor = STOP_HOLD, True
        self._smooth = None

    def step(self, now, target, yaw, allowed):
        # The wheels follow the head through a low-pass: the pan already covers the quick part,
        # and pose jitter must not reverse the wheels (one reversal is a stop and a start).
        if self._smooth is None or not (self.enabled and allowed):
            self._smooth = (now, target)
        else:
            t0, y0 = self._smooth
            k = 1. - math.exp(-max(0., now - t0)/WHEEL_SMOOTH)
            self._smooth = (now, y0 + (target - y0)*k)
        return super().step(now, self._smooth[1], yaw, allowed)

    def wanted(self, error, ff):
        base = abs(self.cal.rate(self.cal.lowest))
        rate = math.copysign(base + self.kp*max(0., abs(error) - self.start_deg*RAMP_FROM), error)
        return rate + (ff if ff*error >= 0 else 0.)

    def estimate(self, yaw, now):
        seen = (yaw.last_good if yaw.last_good is not None else now) - PICTURE_AGE
        return yaw.value - self.pan.model(seen) + self.pending(seen - self.cal.delay, now)


class ComboControl:
    """Pan (ch2) and wheels (ch1) for one head yaw target. step() returns (ch1, ch2)."""

    def __init__(self, cal, table, enabled=True, kp=None, rate_max=None):
        from .standing_look import KP, RATE_MAX
        self.cal, self.table, self.enabled = cal, table, enabled
        self.wheels = BodyWheels(cal, self, enabled, kp or KP, rate_max or RATE_MAX)
        self.pan_offset = 0
        self.pan_log = [(0., 0)]      # only the newest few seconds matter to the model
        self.pan_moves = [(0., 0)]    # every change, for the report
        self.last_pan = None
        self.clamped = 0              # heartbeats the body error was beyond the pan's range
        self.blind_holds = 0

    # TurnControl's interface, for the look's stops: these are the wheels
    @property
    def offset(self):
        return self.wheels.offset

    @property
    def log(self):
        return self.wheels.log

    @property
    def entries(self):
        return self.wheels.entries

    @property
    def centred_at(self):
        return self.wheels.centred_at

    @property
    def estimates(self):
        return self.wheels.estimates

    @property
    def kp(self):
        return self.wheels.kp

    @property
    def rate_max(self):
        return self.wheels.rate_max

    @property
    def limited(self):
        return self.wheels.limited

    @property
    def steps(self):
        return self.wheels.steps

    def seconds_turning(self, end):
        return self.wheels.seconds_turning(end)

    def model(self, t):
        """Head angle the pan offsets so far show at time t: first order, time constant PAN_LAG."""
        angle, last, goal = 0., 0., 0.
        for at, o in self.pan_log:
            if at > t:
                break
            angle = goal + (angle - goal)*math.exp(-max(0., at - last)/self.table.lag)
            last, goal = at, self.table.angle(o)
        return goal + (angle - goal)*math.exp(-max(0., t - last)/self.table.lag)

    def _pan(self, now, offset):
        if offset != self.pan_offset:
            self.pan_offset = offset
            self.pan_log.append((now, offset))
            self.pan_moves.append((now, offset))
            if len(self.pan_log) > 400:           # 8 s of changes: older ones are settled
                start = self.pan_log[-300][0]
                self.pan_log = [(start, self.pan_log[-301][1])] + self.pan_log[-300:]

    def _pan_towards(self, now, want):
        if self.last_pan is not None and now - self.last_pan < PERIOD - 1e-9:
            return
        self.last_pan = now
        off = self.pan_offset
        step = max(-self.table.slew, min(self.table.slew, want - off))
        step = PAN_STEP*int(step/PAN_STEP) if abs(step) >= PAN_STEP else want - off
        self._pan(now, off + step)

    def centre(self, now):
        self.wheels.centre(now)
        self._pan(now, 0)
        return (0, 0)

    def stationary(self, now, pan):
        """Level or sway in place, retaining the calibrated pan limits and angle history."""
        self.wheels.centre(now)
        self._pan_towards(now, pan)
        return (0, self.pan_offset)

    def step(self, now, target, yaw, allowed):
        if not self.enabled:
            return self.centre(now)
        wheels = self.wheels.step(now, target, yaw, allowed)
        self.blind_holds = self.wheels.blind_holds
        if not allowed:
            self._pan_towards(now, 0)                 # back to centre within the slew
            return (wheels, self.pan_offset)
        body = self.wheels.estimate(yaw, now)
        error = target - body
        if abs(error) > self.table.range_deg:
            self.clamped += 1
        self._pan_towards(now, self.table.counts(error))
        return (wheels, self.pan_offset)

    def motion(self, end):
        """Degrees moved by the pan (commanded) and by the wheels (model) over the run."""
        pan = sum(abs(self.table.angle(b) - self.table.angle(a))
                  for (_, a), (_, b) in zip(self.pan_moves, self.pan_moves[1:]))
        wheel = 0.
        for (t0, off), (t1, _) in zip(self.wheels.log, self.wheels.log[1:] + [(end, 0)]):
            wheel += abs(self.cal.rate(off))*max(0., t1 - t0)
        return round(pan, 1), round(wheel, 1)


def combo_offsets(cal):
    """ch1 offsets the wheels may carry: the calibration's own list."""
    return cal.offsets()


def check(cal):
    if not isinstance(cal, Calibration) or cal.channel != 1:
        raise Stop("COMBO turns the body on ch1")
