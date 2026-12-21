"""TURN 1: how fast a standing Beni can turn on ch1, measured up to 75 degrees a second.

Head look on the wheels felt slow; the yaw lagged about 1.15 s, mostly
because 160 counts (about 14 deg/s) was the largest turn ever sent. TURN 1 now measures the turn
rate curve further, in 0.4 s pulses right then left, each followed by 2 s centred:

    5 s level
    for a = 40, 80, 120, 160, 200 counts: +a 0.4 s, rest 2 s, -a 0.4 s, rest 2 s
    for a = 200, 280, 400 (560 if 400 was clean under 60 deg/s): the same with 0.8 s pulses
    3 s level, then the usual gentle end.

A pulse goes only if every earlier one came back clean: turning slower than 3 deg/s 1.0 s after
centring, no more than 45 degrees from the start heading, and no peak rate beyond 75 deg/s. A size
the fit of the earlier pulses predicts above 90 deg/s is never sent. Every TURN stop stays: the
picture lost while turning (blur), Beni moving instead of turning, one pulse beyond 50 degrees,
the net beyond 60, a rate beyond 100 deg/s at any moment, still turning late after centring, and
every standing stop. Writes turn-calibration.json: deg/s per count as a curve, the dead zone,
the delay and the largest size verified clean both ways. HEADLOOK and HEADDRIVE use it.
"""
from __future__ import annotations

import statistics
import time

from . import standing_turn as st

SIZES = (40, 80, 120, 160, 200)     # first stage, 0.4 s; then LONG_SIZES at 0.8 s
PULSE, REST = .4, 2.
GATE_AT, GATE_NET, STOP_NET, STOP_PULSE, LATE_AT = 1., 45., 60., 50., 1.5
PEAK_GATE = 75.               # deg/s: a pulse faster than this ends the run after its rest
PREDICT_MAX = 90.             # deg/s: a size predicted faster than this is not sent
RATE_STOP = 100.              # deg/s at any moment: stop
MOVED = 2.                    # deg/s: a pulse whose peak rate reached this turned Beni
PEAK_AFTER = .3               # s after centring still counted in a pulse's peak rate
TURN_CALIBRATION = "turn-calibration.json"
LONG_SIZES = (200, 280, 400, 560)   # second stage: 0.8 s pulses, so the turn reaches its steady rate
LONG_PULSE = .8
LONG_LAST, LONG_LAST_GATE, LONG_560_UNDER = 560, 400, 60.
LONG_COAST, LONG_TURN_MAX = .15, 42.   # a long pulse predicted to turn more than this is not sent
                                       # (the 50 degree one-pulse stop stays)

st.SHAPES["TURN1"] = st.Shape("TURN1", SIZES, PULSE, REST, None, GATE_AT, GATE_NET, STOP_NET,
                              STOP_PULSE, LATE_AT)


def fit_line(points):
    """(slope, dead) of rate = slope*(counts - dead) through (counts, deg/s) points, or None."""
    if len(points) < 2:
        return None
    try:
        line = statistics.linear_regression([c for c, _ in points], [r for _, r in points])
    except statistics.StatisticsError:
        return None
    if line.slope <= 0:
        return None
    return line.slope, -line.intercept/line.slope


class TurnRate(st.Turn):
    """TURN's level, picture and stops on ch1, with each pulse's peak rate and its own gates.

    Then a second stage (21:25: 0.4 s pulses stopped near 30 deg/s while still speeding up):
    0.8 s pulses at LONG_SIZES, named like "+200 long", whose peak is the steady rate. 560 long
    goes only if 400 long came back clean under LONG_560_UNDER deg/s. The same gates and stops.
    """

    def __init__(self, sizes=None, long_sizes=None, fallback=False):
        sizes = sizes or SIZES
        super().__init__(1, sizes, shape="TURN1")
        # CALIBRATE (Sport turns blur the picture): while the picture has no good match, Beni's
        # gimbal heading fills the yaw, once the clean pulses have shown which way it counts.
        self.fallback = fallback
        self.gimbal_sign = None
        self.agree = 0.               # sum of picture turn x gimbal turn over clean stretches
        self.gimbal_last = None       # (row index, heading deg, picture yaw) at the last row seen
        self.filled = 0               # yaw samples taken from the gimbal
        long_sizes = LONG_SIZES if long_sizes is None else long_sizes
        head, tail = self.plan[:-2], self.plan[-2:]
        self.long = {}
        for a in long_sizes:
            for sign in "+-":
                name = f"{sign}{a} long"
                head += [(name, st.NEUTRAL, LONG_PULSE), (f"rest {name}", st.NEUTRAL, REST)]
                self.offsets[name] = int(f"{sign}{a}")
                self.long[name] = a
        self.plan = head + tail
        self.allowed = tuple(sorted(set(self.sizes) | set(long_sizes)))

    def pulse_of(self, p):
        return LONG_PULSE if p.name in self.long else self.pulse

    def _fill(self, now, watch):
        """Gimbal heading into the yaw while the picture is blurred (CALIBRATE only)."""
        rows = watch.rows
        if not rows or rows[-1][7] is None or self.base_start is None:
            return
        index, heading, at = len(rows), rows[-1][7]/10, rows[-1][0]
        last = self.gimbal_last
        if last is not None and last[0] == index:
            return
        self.gimbal_last = (index, heading, self.yaw.value, at)
        if last is None:
            return
        turn = st.wrap(10*(heading - last[1]))/10
        stale = self.yaw.last_good is None or now - self.yaw.last_good > .1
        if not stale:
            self.agree += (self.yaw.value - last[2]) * turn
            if self.gimbal_sign is None and abs(self.agree) > 20.:
                self.gimbal_sign = 1 if self.agree > 0 else -1
            self.fill_from = None
            return
        if self.gimbal_sign is None:
            return
        if getattr(self, "fill_from", None) is None and self.yaw.last_good is not None and at > last[3]:
            # the first row of a blurred stretch: only the part after the last good picture
            turn *= max(0., min(1., (at - self.yaw.last_good)/(at - last[3])))
        self.fill_from = at
        self.fill_until = now + .4    # rates come from the gimbal until the pictures settle again
        self.yaw.add(now, (-self.gimbal_sign*turn*self.yaw.k, 0., 0., 1.))
        self.gimbal_last = (index, heading, self.yaw.value, at)
        self.filled += 1
        if self.current is not None:
            self.current.gimbal_filled = True

    def gimbal_rate(self, watch, span=.15):
        """Degrees per second from Beni's gimbal heading over the newest span of rows, signed as
        the picture's yaw, or None."""
        rows = [r for r in watch.rows[-10:] if r[7] is not None]
        if len(rows) < 2 or self.gimbal_sign is None:
            return None
        t1, h1 = rows[-1][0], rows[-1][7]
        for r in reversed(rows[:-1]):
            if t1 - r[0] >= span:
                return self.gimbal_sign*st.wrap(h1 - r[7])/10/(t1 - r[0])
        return None

    def _check(self, now, watch):
        if self.fallback:
            self._fill(now, watch)
        super()._check(now, watch)
        p = self.current
        if p is None or self.phase in ("check", "settle", "done"):
            return
        if p.centred is not None and now - p.centred > PEAK_AFTER:
            return
        r = self.yaw.rate()
        if self.fallback and now < getattr(self, "fill_until", 0.):
            # a filled stretch mixes the late picture and the live gimbal: the gimbal's own rate
            r = self.gimbal_rate(watch)
        if r is None:
            return
        if abs(r) > abs(getattr(p, "peak_rate", 0.)):
            p.peak_rate = r
        if abs(r) > RATE_STOP:
            self.stop(now, f"Turning {r:+.0f} deg/s, beyond {RATE_STOP:.0f}")

    def points(self):
        """(|offset|, |peak deg/s|) of each pulse that turned Beni."""
        return [(abs(p.offset), abs(getattr(p, "peak_rate", 0.))) for p in self.pulses
                if abs(getattr(p, "peak_rate", 0.)) >= MOVED]

    def predicted(self, size):
        fit = fit_line(self.points()[-4:])
        return None if fit is None else fit[0]*(size - fit[1])

    def gate(self, now):
        reason = super().gate(now)
        if reason:
            return reason
        for p in self.pulses:
            if abs(getattr(p, "peak_rate", 0.)) > PEAK_GATE:
                return f"pulse {p.name} reached {abs(p.peak_rate):.0f} deg/s"
        name = self.plan[self.index][0]
        if self.long.get(name) == LONG_LAST:
            before = [p for p in self.pulses if self.long.get(p.name) == LONG_LAST_GATE]
            if len(before) < 2 or any(abs(getattr(p, "peak_rate", 0.)) >= LONG_560_UNDER for p in before):
                return f"{name} needs 400 long clean both ways under {LONG_560_UNDER:.0f} deg/s"
        guess = self.predicted(abs(self.offsets[name]))
        if name in self.long and guess is not None and guess*(LONG_PULSE + LONG_COAST) > LONG_TURN_MAX:
            return f"{name} predicted {guess:.0f} deg/s: {guess*(LONG_PULSE + LONG_COAST):.0f} deg in one pulse"
        if guess is not None and guess > PREDICT_MAX:
            return f"{name} predicted {guess:.0f} deg/s"
        return None


def calibrate(trial, table, report_name, clock=time.time):
    """The curve HEADLOOK and HEADDRIVE turn a wanted rate into counts with."""
    clean = {}
    signs = []
    for p in trial.pulses:
        peak = getattr(p, "peak_rate", 0.)
        if abs(peak) >= MOVED:
            signs.append(1 if (peak > 0) == (p.offset > 0) else -1)
        ok = (p.rate_gate is not None and abs(p.rate_gate) < st.GATE_RATE and not p.forward
              and abs(peak) <= PEAK_GATE and abs(peak) >= MOVED)
        side = clean.setdefault(abs(p.offset), {})
        if p.name in getattr(trial, "long", {}):
            if ok:                                # a long pulse's steady rate replaces the short peak
                side[1 if p.offset > 0 else -1] = abs(peak)
        else:
            side[1 if p.offset > 0 else -1] = abs(peak) if ok else None
    both = sorted(a for a, d in clean.items() if d.get(1) and d.get(-1))
    curve = [[a, round((clean[a][1] + clean[a][-1])/2, 1)] for a in both]
    for i in range(1, len(curve)):                # never less rate for more counts
        curve[i][1] = max(curve[i][1], curve[i-1][1])
    still = [a for a, d in clean.items() if all(v is None for v in d.values())
             and all(abs(getattr(p, "peak_rate", 0.)) < MOVED for p in trial.pulses if abs(p.offset) == a)]
    smallest = min(both, default=None)
    dead = max((a for a in still if smallest is None or a < smallest), default=None)
    fit = fit_line([tuple(c) for c in curve])
    if dead is None and fit is not None:
        dead = max(0, round(fit[1]))
    if not dead and smallest:
        dead = smallest//2            # 21:25 wrote 0: no still size seen, the fit crossed below 0
    delays = [r["delay_ms"]/1000 for r in table if r.get("delay_ms") is not None]
    sign = None
    if signs:
        sign = 1 if sum(signs) > 0 else -1
    return dict(
        channel=1, usable=len(curve) >= 2 and sign is not None,
        curve=curve, dead_zone_counts=dead, sign=sign,
        deg_s_per_count=round(fit[0], 4) if fit else None,
        verified_cap=max(both, default=0), largest_sent=max((abs(p.offset) for p in trial.pulses), default=0),
        top_deg_s=curve[-1][1] if curve else None,
        delay_s=round(statistics.median(delays), 3) if delays else None,
        pulses=[dict(pulse=p.name, peak_deg_s=round(getattr(p, "peak_rate", 0.), 1),
                     rate_1s=None if p.rate_gate is None else round(p.rate_gate, 2),
                     back_deg=None if p.back is None else round(p.back, 2), forward=p.forward)
                for p in trial.pulses],
        finished_early=trial.finished_early, reason=trial.reason,
        time=clock(), date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), report=report_name)


def calibration_name(gear=1):
    """Standard (gear 1, every TURN 1 so far) keeps its name; Soft and Sport have their own."""
    return TURN_CALIBRATION if gear == 1 else f"turn-calibration-g{gear}.json"


def load(folder, now=None, gear=1):
    """The newest usable turn calibration for a gear, or None."""
    import json
    now = time.time() if now is None else now
    try:
        data = json.loads(st.calibration_path(folder, calibration_name(gear)).read_text())
        age = now - float(data["time"])
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if age < 0 or not data.get("usable") or not data.get("curve"):
        return None
    if data.get("sign") not in (1, -1) or not data.get("verified_cap"):
        return None
    return data


def rate_at(curve, dead, counts):
    """deg/s for |counts| from the curve: linear from the dead zone, held beyond the last point."""
    pts = [(dead or 0, 0.)] + [(c, r) for c, r in curve]
    a = abs(counts)
    if a <= pts[0][0]:
        return 0.
    for (c0, r0), (c1, r1) in zip(pts, pts[1:]):
        if a <= c1:
            return r0 + (r1 - r0)*(a - c0)/max(c1 - c0, 1e-9)
    return pts[-1][1]


def counts_for(curve, dead, rate):
    """|counts| for a wanted |deg/s| from the curve (inverse of rate_at), never past its end."""
    pts = [(dead or 0, 0.)] + [(c, r) for c, r in curve]
    want = abs(rate)
    if want <= 0:
        return 0
    for (c0, r0), (c1, r1) in zip(pts, pts[1:]):
        if want <= r1:
            return c0 + (c1 - c0)*(want - r0)/max(r1 - r0, 1e-9)
    return pts[-1][0]
