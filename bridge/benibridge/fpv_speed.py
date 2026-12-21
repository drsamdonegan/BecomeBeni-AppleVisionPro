"""Fast top speed: no extra speed restriction, full speed only at the far end of a forward push,
reverse unchanged.

Forward pushes drive in Sport; backward, spins in place and rest stay in Standard exactly as before.
The gear changes only on a heartbeat whose throttle is zero. In Sport the first 70% of the push gives
about the speed today's Standard gives at the same hand position; the last 30% ramps to Sport full.

The Sport speed for each count is unknown until Beni has driven in Sport: until then it is ASSUMED to
be twice Standard's (Beni's stock 2.0 m/s top speed against 0.96 m/s measured in Standard). Every live
run measures it (Beni's speed 400 ms after each steady command, as the run review does), stores it
with the other calibrations and the next run's map uses what was measured. A Sport that drives no
faster than Standard is reported as ignored, and the next runs stay in Standard."""
from __future__ import annotations

import bisect
import json
import statistics
import time
from pathlib import Path

SPORT, STANDARD = 2, 1
KNEE = .70                     # share of the push that keeps today's speeds
ASSUMED_FACTOR = 2.0           # Sport speed against Standard at the same counts, until measured
STORE_NAME = "speed-calibration.json"
LAG_S = .4                     # Beni's speed is read this long after the command
STEADY_S = .25                 # the command must not have changed over this long before
SAMPLES_KEPT = 300             # per 100-count bucket and gear
ENOUGH = 15                    # samples in a bucket before it counts as measured
MEASURED_BUCKETS = 3           # measured buckets before the Sport table replaces the assumption
IGNORED_RATIO = 1.15
BAND = 50                      # counts a "steady" command may wander while a sample is taken           # Sport no faster than this times Standard: Beni ignored the gear

# Standard gear, measured in the live run of 21 December 2026 (122509, all segments): median cm/s
# 400 ms after each forward ch0, 100-count buckets.
STANDARD_TABLE = ((0, 0.), (200, 3.), (300, 11.), (400, 25.), (500, 38.), (600, 52.), (700, 64.),
                  (800, 80.), (900, 83.), (1000, 96.))


def monotone(table):
    """Sorted by counts, speeds never falling (noise in a measured table cannot fold the map)."""
    out, top = [], 0.
    for c, v in sorted(table):
        top = max(top, float(v))
        out.append((int(c), top))
    if not out or out[0][0] > 0:
        out.insert(0, (0, 0.))
    return tuple(out)


def speed_at(table, counts):
    cs = [c for c, _ in table]
    i = bisect.bisect_right(cs, counts)
    if i == 0:
        return table[0][1]
    if i >= len(table):
        return table[-1][1]
    (c0, v0), (c1, v1) = table[i-1], table[i]
    return v0 + (v1 - v0)*(counts - c0)/(c1 - c0)


def counts_for(table, speed):
    """The fewest counts that give at least this speed (the table's top if none)."""
    for (c0, v0), (c1, v1) in zip(table, table[1:]):
        if v1 >= speed:
            return c1 if v1 == v0 else c0 + (c1 - c0)*max(0., speed - v0)/(v1 - v0)
    return table[-1][0]


class SpeedMap:
    """Forward hand position p (0...1, before the curve) to Sport counts."""

    def __init__(self, standard=STANDARD_TABLE, sport=None, start=200, curve=2., full=1000):
        self.standard = monotone(standard)
        self.assumed = sport is None
        self.sport = monotone(sport if sport is not None
                              else [(c, v*ASSUMED_FACTOR) for c, v in self.standard])
        self.start, self.curve, self.full = start, curve, full
        self.knee_counts = self._today(KNEE)

    def _today(self, p):
        standard_counts = self.start + (p**self.curve)*(self.full - self.start)
        want = speed_at(self.standard, standard_counts)
        return max(self.start, min(self.full, counts_for(self.sport, want)))

    def counts(self, p):
        p = max(0., min(1., p))
        if p <= 0:
            return 0
        if p <= KNEE:
            return round(self._today(p))
        return round(self.knee_counts + (self.full - self.knee_counts)*(p - KNEE)/(1 - KNEE))


class Samples:
    """Beni's speed against the steady command it was given LAG_S before, by gear."""

    def __init__(self):
        self.commands = []            # (Mac time, ch0, ch1, gear)
        self.got = {}                 # (gear, bucket) -> [cm/s]

    def command(self, now, ch0, ch1, gear):
        if not self.commands or self.commands[-1][1:] != (ch0, ch1, gear):
            self.commands.append((now, ch0, ch1, gear))
            del self.commands[:-2000]

    def row(self, t, speed):
        """A sample when every command over the STEADY_S before t - LAG_S stayed within BAND counts
        of the one then, in one gear, going straight (real hands are never exactly still)."""
        if speed is None or not self.commands:
            return
        at = t - LAG_S
        times = [c[0] for c in self.commands]
        i = bisect.bisect_right(times, at) - 1
        if i < 0 or self.commands[0][0] > at - STEADY_S:
            return
        _, ch0, ch1, gear = self.commands[i]
        j = max(0, bisect.bisect_right(times, at - STEADY_S) - 1)
        window = self.commands[j:i + 1]
        if (ch0 > 0 and all(c[3] == gear and abs(c[1] - ch0) <= BAND and abs(c[2]) < 100
                            and c[1] > 0 for c in window)):
            bucket = min(1000, max(100, int(round(ch0/100))*100))
            self.got.setdefault((gear, bucket), []).append(float(speed))


def load(store):
    try:
        data = json.loads((Path(store)/STORE_NAME).read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def section(data, cap=None):
    """The samples taken under one Beni top-speed setting (max_speed, m/s). With no cap: the last
    one seen, else the samples from before the setting was read (21 December and earlier)."""
    caps = data.get("caps") or {}
    if cap is None:
        cap = data.get("last_cap")
    if cap is None:
        return data
    return caps.get(f"{float(cap):g}") or {}


def tables(data, cap=None):
    """(Standard table, Sport table or None if still assumed, Sport ignored?) from the store.
    Samples from before Beni's top-speed setting was read never turn Fast off: that setting is
    raised at the next run's start, so they may be stale (21 December)."""
    legacy = cap is None and data.get("last_cap") is None
    std, sport, ignored = _tables(section(data, cap))
    return std, sport, ignored and not legacy


def _tables(data):
    def table(gear):
        rows = []
        for bucket, speeds in (data.get(str(gear)) or {}).items():
            if len(speeds) >= ENOUGH:
                rows.append((int(bucket), statistics.median(speeds)))
        return rows
    standard = table(STANDARD)
    sport = table(SPORT)
    std = monotone(list(STANDARD_TABLE) if len(standard) < MEASURED_BUCKETS else standard)
    # Full push alone settles it: no faster than Standard at 1000 counts means Fast gains nothing.
    # (Standard's 1000 is this store's when it has ENOUGH, else the 21 December measurement.)
    full = dict(sport).get(1000)
    if full is not None and full < IGNORED_RATIO*speed_at(std, 1000):
        return std, (sport if len(sport) >= MEASURED_BUCKETS else None), True
    if len(sport) < MEASURED_BUCKETS:
        return std, None, False
    ratios = [v/speed_at(std, c) for c, v in sport if speed_at(std, c) > 5]
    ignored = bool(ratios) and statistics.median(ratios) < IGNORED_RATIO
    return std, sport, ignored


def save(store, samples, fault_in_sport=None, cap=None):
    """Add a segment's samples to the store, under the top-speed setting in force (cap) when it
    was read. Returns a short summary for the report."""
    data = load(store)
    part = data
    if cap is not None:
        data["last_cap"] = float(cap)
        part = data.setdefault("caps", {}).setdefault(f"{float(cap):g}", {})
    for (gear, bucket), speeds in samples.got.items():
        kept = part.setdefault(str(gear), {}).setdefault(str(bucket), [])
        kept.extend(round(v, 1) for v in speeds)
        del kept[:-SAMPLES_KEPT]
    if fault_in_sport:
        data.setdefault("faults_in_sport", []).append([time.time(), fault_in_sport])
        del data["faults_in_sport"][:-20]
    data["time"] = time.time()
    try:
        Path(store).mkdir(parents=True, exist_ok=True)
        (Path(store)/STORE_NAME).write_text(json.dumps(data))
    except OSError:
        pass
    return summary(data, samples, cap)


def summary(data, samples=None, cap=None):
    std, sport, ignored = tables(data, cap)
    this = {f"g{g}:{b}": [len(v), round(statistics.median(v))] for (g, b), v in sorted((samples.got
            if samples else {}).items())}
    return dict(sport_table=("measured" if sport else "assumed (twice Standard)"),
                sport_cm_s=[[c, round(v)] for c, v in (sport or [])],
                standard_cm_s=[[c, round(v)] for c, v in std],
                sport_ignored=ignored, faults_in_sport=data.get("faults_in_sport", [])[-5:],
                beni_max_speed=cap if cap is not None else data.get("last_cap"),
                this_segment=this)
