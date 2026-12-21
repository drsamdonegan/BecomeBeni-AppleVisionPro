"""Headset look: the headset view's pitch follow, plus left and right.

Two ways to look left and right, chosen from HOLD's look-calibration.json (or HEADLOOK WHEELS):

  * PAN, the default. HOLD and the first TURN showed ch2 on a standing Beni acts as a head
    angle: an offset held turns the camera to a matching angle (about 0.18 deg a count, positive
    right) and it springs back at centre. So the camera yaw target is the head yaw, and the ch2
    offset is that angle divided by degrees per count: a position, slew limited, clamped to the
    verified range, never a stop for the wearer's head. See PanControl.
  * WHEELS: the turn-rate controller below (TurnControl), from TURN 1 on ch1.

The original notes follow.

Move Beni's view up, down, left and right while Beni is standing (tilt plus turn on wheels). A standing
Beni cannot pan its head alone, so left and right is Beni turning on its wheels.

Up and down is standing_view's follow, unchanged: same control law, phases, takeover, Watch
and every stop. Added here:

  * Camera yaw from Beni's own pictures. The decoder worker measures each picture's shift
    against the one before (as TURN does) and, for every picture that becomes a JPEG, sends the
    shift with it. The Mac adds the shifts up, so each picture carries its own yaw: Beni Nod
    turns the room-fixed panel by exactly that picture's yaw, with no timing guess.
  * A turn controller. Head yaw (from Begin, right positive, gain 1, clamped to HEAD_LIMIT) is
    the target. The error is target minus Beni's estimated yaw now: the newest picture's yaw
    plus the turn already requested that the picture cannot show yet (the rate model below over
    the picture's age and the turn delay). Turning starts beyond START_DEG and stops inside
    STOP_DEG, so small looks are covered by the panel alone. The request is a rate,
    clamp(KP x error, RATE_MAX), converted to counts on one turn channel with the calibration,
    quantised and slew limited. It returns to centre at once on any stop, a late or missing head
    pose, outside following, and when the picture yaw has been unavailable for BLIND seconds.
  * Extra stops (only added): camera yaw beyond YAW_STOP from the start, still turning faster
    than LATE_RATE LATE_AT after centring, and distance counters rising while the picture shows
    no turn ("Beni moved instead of turning"). ch0 (forward/back) is centre in every word.

The tag of each picture is bpt2 (bpt1 plus camera yaw):

    bpt2 | u32 picture | i32 camera-up pitch, hundredths | i32 camera yaw, hundredths, right
         | u32 Mac ms | u16 focal tenths of a pixel | u8 flags (1 no picture, 2 yaw held)
         | HMAC-SHA256(key, session id + all of the above)

Every value marked CALIBRATION waits for the TURN results and can be set from
the prompt without a code change.
"""
from __future__ import annotations

import math
import signal
import statistics
import struct
import sys
import time
from collections import Counter
from pathlib import Path

from . import standing_follow as follow, standing_view as view, video_measure as vm
from .pan_trial import Headset, POSE_LIMIT
from .standing_follow import FOLLOW, FOLLOW_STEPS, GAIN, LEAD, Follow, Stop
from .standing_nod import CENTRE, PERIOD, words
from . import standing_turn as st
from .standing_turn import SHIFTS, Yaw, counted, odometer


# ---- CALIBRATION: placeholders until the TURN runs are read ---------------------------------
class Calibration:
    channel = 2               # turn channel: 2 (TURN) or 1 (TURN 1)
    deg_s_per_count = .10     # yaw rate per count beyond dead_counts
    dead_counts = 20          # offset below which Beni does not turn
    min_counts = 40           # smallest offset ever sent (TURN's smallest that turned)
    sign = 1                  # +1 when a positive offset turns Beni right
    delay = .15               # seconds from a request to Beni starting to turn
    step_counts = 10          # offsets are multiples of this
    max_counts = 160          # largest offset ever sent: TURN's largest tested
    slew_counts = 20          # most an offset grows per heartbeat (shrinking is immediate)
    curve = None              # TURN 1's [[counts, deg/s], ...]: replaces the one slope when present
    source = "defaults"

    def __init__(self, **values):
        for key, value in values.items():
            if not hasattr(Calibration, key):
                raise ValueError(key)
            setattr(self, key, value)
        if self.channel not in SHIFTS or self.sign not in (1, -1):
            raise ValueError("Unknown turn channel or sign")
        limit = 800 if self.curve else 160         # beyond 160 only with TURN 1's verified curve
        if not 0 <= self.dead_counts < self.min_counts <= self.max_counts <= limit:
            raise ValueError("Turn counts out of order")
        if not .01 <= self.deg_s_per_count <= 1 or not 0 <= self.delay <= .6:
            raise ValueError("Turn rate or delay out of range")

    @property
    def lowest(self):
        """Smallest offset sent: min_counts rounded up to a step."""
        return self.step_counts*math.ceil(self.min_counts/self.step_counts)

    @property
    def highest(self):
        return self.step_counts*(self.max_counts//self.step_counts)

    def offsets(self):
        """Every offset the turn channel may carry."""
        sizes = range(self.lowest, self.highest+1, self.step_counts)
        return (0,) + tuple(s for m in sizes for s in (m, -m))

    def rate(self, offset):
        """Model yaw rate in degrees a second, right positive, for an offset."""
        if not offset:
            return 0.
        if self.curve:
            from .standing_turnrate import rate_at
            size = rate_at(self.curve, self.dead_counts, min(abs(offset), self.max_counts))
        else:
            size = self.deg_s_per_count*max(0, abs(offset)-self.dead_counts)
        return self.sign*math.copysign(size, offset)

    @property
    def top_rate(self):
        """deg/s at the largest offset sent."""
        return abs(self.rate(self.highest))

    def counts(self, rate):
        """The allowed offset nearest to a wanted rate, right positive. 0 for no rate."""
        if not rate:
            return 0
        if self.curve:
            from .standing_turnrate import counts_for
            want = counts_for(self.curve, self.dead_counts, abs(rate))
        else:
            want = self.dead_counts + abs(rate)/self.deg_s_per_count
        size = max(self.lowest, min(self.highest, self.step_counts*round(want/self.step_counts)))
        return int(self.sign*math.copysign(size, rate))

    def as_dict(self):
        return {k: getattr(self, k) for k in ("channel", "deg_s_per_count", "dead_counts",
                                              "min_counts", "sign", "delay", "step_counts",
                                              "max_counts", "slew_counts", "curve", "source")}


RISE_S = .3                   # zero to the largest offset takes at least this long (15 heartbeats)


def wheels_calibration(folder, now=None, gear=1):
    """WHEELS from TURN 1's calibration for this gear (Standard's when that gear has none yet),
    else TURN 1's first numbers to 160."""
    from . import standing_turnrate as tr
    data = tr.load(folder, now, gear) or (tr.load(folder, now) if gear != 1 else None)
    if data is None:
        return Calibration(**WHEELS_DEFAULTS), "No TURN 1 rate curve: wheels up to 160 counts (about 14 deg/s)."
    cap = 10*(int(data["verified_cap"])//10)
    dead = int(data.get("dead_zone_counts") or WHEELS_DEFAULTS["dead_counts"])
    lowest = max(dead + 10, WHEELS_DEFAULTS["min_counts"] if dead < 40 else dead + 10)
    try:
        cal = Calibration(channel=1, deg_s_per_count=max(.01, min(1., data.get("deg_s_per_count") or .1)),
                          dead_counts=dead, min_counts=min(lowest, cap), sign=int(data["sign"]),
                          delay=max(0., min(.6, data.get("delay_s") or WHEELS_DEFAULTS["delay"])),
                          max_counts=cap, slew_counts=max(20, math.ceil(cap*PERIOD/RISE_S)),
                          curve=[[int(c), float(r)] for c, r in data["curve"]],
                          source=data.get("report", "turn-calibration.json"))
    except (KeyError, TypeError, ValueError) as exc:
        return Calibration(**WHEELS_DEFAULTS), f"TURN 1 curve unusable ({exc}): wheels up to 160 counts."
    return cal, (f"TURN 1 curve ({cal.source}): wheels up to {cal.max_counts} counts,"
                 f" about {cal.top_rate:.0f} deg/s.")


# ---- PAN: ch2 as a head angle ----------------------------------------------------------------
PAN_DEFAULT_DPC = .18     # degrees a count (first TURN: +20 counts held about 3.5 deg)
PAN_DEFAULT_MAX = 60      # counts, with no HOLD calibration: about 11 degrees
PAN_STEP = 2              # pan offsets are multiples of this
PAN_SLEW = 6              # most the offset changes per heartbeat, either way
PAN_START, PAN_STOP = .5, .25   # degrees: dead band with hysteresis on the commanded angle
PAN_PULL = 3.             # seconds: time constant pulling the picture yaw toward the model
PAN_HEAD_LIMIT = 90.      # degrees of head yaw considered; the clamp is the verified range
CAL_AGE = float("inf")    # calibrations no longer expire
PAN_MIN_RANGE = 20.       # degrees: a head pan with less reach than this is not the look path
LOOK_CALIBRATION = "look-calibration.json"
WHEELS_DEFAULTS = dict(channel=1, deg_s_per_count=.12, dead_counts=25, min_counts=40, sign=1, delay=.15)


class PanCalibration:
    def __init__(self, deg_per_count=PAN_DEFAULT_DPC, sign=1, max_counts=PAN_DEFAULT_MAX,
                 delay=.2, t63=.25, slew=PAN_SLEW, source="default"):
        if not .02 <= deg_per_count <= 1 or sign not in (1, -1):
            raise ValueError("Pan degrees per count or sign out of range")
        if not PAN_STEP <= max_counts <= 320 or not 1 <= slew <= 20:
            raise ValueError("Pan counts out of range")
        self.deg_per_count, self.sign = deg_per_count, sign
        self.max_counts = PAN_STEP*(int(max_counts)//PAN_STEP)
        self.delay = max(0., min(.6, delay or 0.))
        self.t63 = max(0., min(1., t63 or 0.))
        self.slew, self.source = int(slew), source
        self.channel = 2

    @property
    def limit_deg(self):
        return self.deg_per_count*self.max_counts

    def offsets(self):
        return (0,) + tuple(s for m in range(PAN_STEP, self.max_counts+1, PAN_STEP) for s in (m, -m))

    def counts(self, angle):
        """The allowed offset for a camera yaw angle, right positive."""
        n = round(angle/self.deg_per_count/PAN_STEP)*PAN_STEP
        return int(self.sign*max(-self.max_counts, min(self.max_counts, n)))

    def angle(self, offset):
        return self.sign*offset*self.deg_per_count

    def as_dict(self):
        return dict(mode="PAN", channel=2, deg_per_count=self.deg_per_count, sign=self.sign,
                    max_counts=self.max_counts, limit_deg=round(self.limit_deg, 1),
                    delay=self.delay, t63=self.t63, slew_counts=self.slew, source=self.source)


def load_calibration(folder, now=None):
    """('PAN', PanCalibration) or ('WHEELS', None) from HOLD's file, and a line saying why."""
    import json
    now = time.time() if now is None else now
    path = st.calibration_path(folder, LOOK_CALIBRATION)
    try:
        data = json.loads(path.read_text())
        age = now - float(data["time"])
    except (OSError, ValueError, KeyError, TypeError):
        return "PAN", PanCalibration(), ("No HOLD calibration: PAN at 0.18 deg a count, limited to"
                                         " +-60 counts (about 11 deg). Run HOLD first to widen it.")
    if not 0 <= age <= CAL_AGE:
        return "PAN", PanCalibration(), ("HOLD calibration older than 12 h: PAN at 0.18 deg a count,"
                                         " +-60 counts. Run HOLD again to widen it.")
    if data.get("behaviour") == "rate":
        return "WHEELS", None, "HOLD found a turn rate, not a head angle: WHEELS on ch1."
    reach = data.get("range_deg")
    if reach is None and data.get("deg_per_count") and data.get("largest_verified_offset"):
        reach = float(data["deg_per_count"])*int(data["largest_verified_offset"])
    if reach is not None and reach < PAN_MIN_RANGE:
        return "WHEELS", None, (f"HOLD: Beni's head pans only about {reach:.0f} deg on ch2, under"
                                f" {PAN_MIN_RANGE:.0f}: WHEELS on ch1.")
    try:
        cal = PanCalibration(float(data["deg_per_count"]), int(data["sign"]),
                             int(data["largest_verified_offset"]), data.get("delay_s"),
                             data.get("t63_s"), source=data.get("report", LOOK_CALIBRATION))
    except (KeyError, TypeError, ValueError):
        return "PAN", PanCalibration(), "HOLD calibration unusable: PAN at 0.18 deg a count, +-60 counts."
    return "PAN", cal, (f"HOLD calibration ({cal.source}): PAN at {cal.deg_per_count} deg a count,"
                        f" +-{cal.max_counts} counts ({cal.limit_deg:.0f} deg).")


class PanControl:
    """ch2 offsets for a camera yaw target. Same interface as TurnControl.

    follow: towards the target within the slew. hold: keep the offset (a short pose gap).
    ramp: towards centre within the slew (pose lost, end of run). stop: centre at once.
    """

    def __init__(self, cal, enabled=True):
        self.cal, self.enabled = cal, enabled
        self.offset = 0
        self.log = [(0., 0)]
        self.last_step = None
        self.moving = False
        self.entries = 0
        self.blind_holds = 0          # PAN has no blind rule: always 0
        self.centred_at = None
        self.estimates = []
        self.clamped = 0              # heartbeats the target was beyond the verified range

    def _set(self, now, offset):
        if offset != self.offset:
            if self.offset and not offset:
                self.centred_at = now
            self.offset = offset
            self.log.append((now, offset))
        return offset

    def centre(self, now):
        self.moving = False
        return self._set(now, 0)

    def _towards(self, now, want):
        if self.last_step is not None and now - self.last_step < PERIOD - 1e-9:
            return self.offset
        self.last_step = now
        off = self.offset
        step = max(-self.cal.slew, min(self.cal.slew, want - off))
        step = PAN_STEP*int(step/PAN_STEP) if abs(step) >= PAN_STEP else (want - off)
        return self._set(now, off + step)

    def model(self, t):
        """Camera yaw the offsets so far should have produced by time t: delayed and lagged."""
        when = t - self.cal.delay - self.cal.t63
        off = 0
        for at, o in self.log:
            if at > when:
                break
            off = o
        return self.cal.angle(off)

    def step(self, now, target, yaw=None, allowed=True, mode=None):
        mode = mode or ("follow" if allowed else "stop")
        if not self.enabled or mode == "stop":
            return self.centre(now)
        if mode == "hold":
            return self.offset
        if mode == "ramp":
            self.moving = False
            return self._towards(now, 0)
        limit = self.cal.limit_deg
        if abs(target) > limit:
            self.clamped += 1
        aim = max(-limit, min(limit, target))
        error = aim - self.cal.angle(self.offset)
        if not self.moving and abs(error) > PAN_START:
            self.moving = True
            self.entries += 1
        elif self.moving and abs(error) < PAN_STOP:
            self.moving = False
        if not self.moving:
            return self.offset
        new = self._towards(now, self.cal.counts(aim))
        if len(self.estimates) < 20000:
            self.estimates.append((round(now, 3), round(aim, 2), round(self.cal.angle(new), 2), new))
        return new

    def seconds_turning(self, end):
        total = 0.
        for (t0, off), (t1, _) in zip(self.log, self.log[1:] + [(end, 0)]):
            if off:
                total += max(0., t1-t0)
        return total


# ---- controller and limits ------------------------------------------------------------------
KP = 4.0                  # degrees a second wanted per degree of error (2.0 was a 0.5 s lag)
RATE_MAX = 30.            # degrees a second, largest rate asked for without a TURN 1 curve
RATE_CEILING = 75.        # degrees a second, largest ever asked for (TURN 1's gate)
START_DEG, STOP_DEG = 3., 1.5  # dead band with hysteresis: start beyond, stop inside
FF_SPAN = .1              # seconds over which the target's rate is taken for feed-forward
FF_STILL = 5.             # deg/s: a target moving faster than this keeps the turn going
HEAD_LIMIT = 60.          # degrees: head yaw target clamp for this first version
PICTURE_AGE = view.VIDEO_LAG   # seconds a picture's content is behind its arrival
BLIND = .3                # seconds without a good picture measurement: centre
YAW_STOP = 90.            # degrees of camera yaw from the start
LATE_RATE, LATE_AT = 5., .8    # still turning this fast this long after centring: stop
LATE_CONFIRM = .5         # COMBO: the late reading is confirmed this much later before stopping
PAN_RATE_S, PAN_BUSY_DEG_S, LATE_WAIT = .25, 4., 3.   # COMBO: body rate once the pan settles
FORWARD = .05             # metres of distance counter beyond rocking while the picture holds
STILL = .5                # degrees: the picture did not turn
FRESH_S = .3              # s: a picture yaw older than this cannot say the body did not turn
TAG = struct.Struct(">4sIiiIHB")
FLAG_NO_PICTURE, FLAG_YAW_HELD = 1, 2
LOOK_HEADSET = dict(wait="lookWait", check="lookCheck", center="lookCenter",
                    follow="lookFollow", end="lookEnd")


def look_words(media, channel, offsets, steps=FOLLOW_STEPS):
    """The whole allowlist, built and audited before anything is sent.

    Keys (pitch count k, turn offset): every standing pitch word, each with the turn channel at
    centre or one allowed offset. The other drive channels are centre in every word. Plain k
    keys are the turn at centre, for the link's own level requests on close.
    """
    if channel not in SHIFTS:
        raise Stop("Unknown turn channel")
    pitch = words(media, steps)
    other = 3 - channel
    result = {}
    for k in range(-steps, steps+1):
        for off in offsets:
            if off == 0:
                result[(k, 0)] = pitch[k]
                continue
            word = media.RcHeartbeat(**{"ch3": CENTRE+k, "nav_flag": 1, f"ch{channel}": 1000+off}).pack()
            base = (1000 | 1000 << 11 | 1000 << 22 | (CENTRE+k) << 33 | 31 << 39 | 16 << 45 | 1 << 56)
            if word != (base + (off << SHIFTS[channel])).to_bytes(8, "little"):
                raise Stop("Unexpected standing look format")
            hb = media.RcHeartbeat.unpack(word)
            if (hb.ch0 != 1000 or getattr(hb, f"ch{other}") != 1000
                    or getattr(hb, f"ch{channel}") != 1000+off or hb.ch3 != CENTRE+k
                    or any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                            hb.jump_mode, hb.third_person_mode, hb.no_liveview, hb.max_speed))):
                raise Stop("Unexpected standing look format")
            result[(k, off)] = word
    if len(set(result.values())) != len(result):
        raise Stop("Unexpected standing look format")
    for k in range(-steps, steps+1):
        result[k] = result[(k, 0)]
    return result


class LookYaw(Yaw):
    """TURN's picture yaw; each measurement answers (yaw, held) for its picture."""

    def blind(self, now):
        return self.last_good is None or now - self.last_good > BLIND

    def add(self, t, record):
        super().add(t, record)
        return self.value, self.last_good != t


class TurnControl:
    """Rate requests on the turn channel from the head-yaw error. Only ever centres at once."""

    def __init__(self, cal, enabled=True, kp=KP, rate_max=RATE_MAX):
        self.cal, self.enabled, self.kp, self.rate_max = cal, enabled, kp, rate_max
        self.offset = 0
        self.turning = False
        self.log = [(0., 0)]          # (Mac time, offset) at each change
        self.last_step = None
        self.entries = 0              # times the error left the dead band
        self.blind_holds = 0          # times turning was centred for a missing picture yaw
        self.blind = False
        self.centred_at = None        # Mac time the offset last went to centre from a turn
        self.estimates = []           # (Mac time, target, estimate, offset) at each step
        self.targets = []             # (Mac time, target) of the newest FF_SPAN and a little more
        self.ff = 0.                  # deg/s the target is moving: the head's own turn rate
        self.limited = 0              # steps whose wanted rate was beyond the largest offset
        self.steps = 0
        self.start_deg, self.stop_deg = START_DEG, STOP_DEG
        self.ff_start = None          # deg/s: a head turning faster than this starts the wheels too
        self.trim = None              # (deg, s): an error beyond deg with the head still for s starts too
        self._quiet = None
        self.stop_hold = 0.           # s the stop condition must hold before the wheels stop
        self.floor = False            # while turning, never drop under the lowest moving offset
        self._settling = None

    def target_rate(self, now, target):
        self.targets.append((now, target))
        while len(self.targets) > 2 and now - self.targets[1][0] >= FF_SPAN:
            self.targets.pop(0)
        t0, y0 = self.targets[0]
        self.ff = (target - y0)/(now - t0) if now - t0 >= FF_SPAN/2 else 0.
        return self.ff

    def pending(self, since, now):
        """Degrees of turn requested from since to now: the model over the offset history."""
        total, end = 0., now
        for t, off in reversed(self.log):
            start = max(t, since)
            if end > start:
                total += self.cal.rate(off)*(end-start)
            if t <= since:
                break
            end = t
        return total

    def estimate(self, yaw, now):
        """Beni's yaw once every request so far has acted: the newest picture plus the rest."""
        seen = (yaw.last_good if yaw.last_good is not None else now) - PICTURE_AGE
        return yaw.value + self.pending(seen - self.cal.delay, now)

    def _set(self, now, offset):
        if offset != self.offset:
            if self.offset and not offset:
                self.centred_at = now
            self.offset = offset
            self.log.append((now, offset))
        return offset

    def centre(self, now):
        self.turning = False
        return self._set(now, 0)

    def step(self, now, target, yaw, allowed):
        if not (self.enabled and allowed):
            self.blind = False
            return self.centre(now)
        if yaw.blind(now):
            if not self.blind:
                self.blind = True
                self.blind_holds += 1
            return self.centre(now)
        self.blind = False
        estimate = self.estimate(yaw, now)
        error = target - estimate
        ff = self.target_rate(now, target)
        if self.trim and abs(error) > self.trim[0] and abs(ff) < FF_STILL:
            self._quiet = now if self._quiet is None else self._quiet
        else:
            self._quiet = None
        trimmed = self.trim is not None and self._quiet is not None and now - self._quiet >= self.trim[1]
        if not self.turning and (abs(error) > self.start_deg or trimmed
                                 or (self.ff_start is not None and abs(ff) > self.ff_start)):
            self.turning = True
            self.entries += 1
        elif self.turning and abs(error) < self.stop_deg and abs(ff) < FF_STILL:
            self._settling = now if self._settling is None else self._settling
            if now - self._settling >= self.stop_hold - 1e-9:
                self.turning = False
                self._settling = None
        else:
            self._settling = None
        if not self.turning:
            return self.centre(now)
        if self.last_step is not None and now - self.last_step < PERIOD - 1e-9:
            return self.offset            # one change per heartbeat
        self.last_step = now
        # Feed-forward: turn at the rate the head is turning, plus KP for what is left over.
        wanted = self.wanted(error, ff)
        self.steps += 1
        if abs(wanted) > min(self.rate_max, self.cal.top_rate):
            self.limited += 1
        want = self.cal.counts(max(-self.rate_max, min(self.rate_max, wanted)))
        off = self.offset
        if self.floor:
            if off and want and (want > 0) != (off > 0) and abs(error) < self.start_deg:
                self.turning = False              # a small overshoot: stop, never reverse for it
                return self.centre(now)
            if not want and wanted and abs(error) >= self.stop_deg:
                want = int(math.copysign(self.cal.lowest, wanted))   # keep rolling slowly
        if not want or (off and (want > 0) != (off > 0)):
            new = 0                       # reversing goes through centre
        elif abs(want) <= abs(off):
            new = want
        else:
            size = min(abs(want), max(abs(off) + self.cal.slew_counts, self.cal.lowest))
            size = self.cal.step_counts*(size//self.cal.step_counts)
            new = int(math.copysign(size, want))
        if len(self.estimates) < 20000:
            self.estimates.append((round(now, 3), round(target, 2), round(estimate, 2), new))
        return self._set(now, new)

    def wanted(self, error, ff):
        """Feed-forward: turn at the rate the head is turning, plus KP for what is left over."""
        return self.kp*error + (ff if ff*error >= 0 else 0.)

    def seconds_turning(self, end):
        total = 0.
        for (t0, off), (t1, _) in zip(self.log, self.log[1:] + [(end, 0)]):
            if off:
                total += max(0., t1-t0)
        return total


class LookFollow(Follow):
    """The follow, unchanged, plus head yaw, the camera yaw and the turn request."""

    def __init__(self, follow=FOLLOW, lead=LEAD, gain=GAIN, cal=None, turning=True,
                 kp=KP, rate_max=RATE_MAX, pan_table=None):
        super().__init__(follow, lead, gain)
        self.cal = cal or Calibration()
        self.pan = isinstance(self.cal, PanCalibration)
        self.combo = pan_table is not None and not self.pan
        self.yaw = LookYaw()
        if self.combo:
            from .standing_combo import ComboControl
            self.turn = ComboControl(self.cal, pan_table, turning, kp, rate_max)
        else:
            self.turn = PanControl(self.cal, turning) if self.pan else TurnControl(self.cal, turning, kp, rate_max)
        self.breaks_seen = 0
        self.reanchors = 0
        self.last_pull = None
        self.ending = False           # PAN: ramping the offset to centre before the gentle end
        self.offset = 0
        self.head_yaw = self.head_yaw_at = None
        self.yaw_poses = []           # [Mac time, head yaw tenths]
        self.zeroed = False           # camera yaw counts from the centre phase start
        self.center_at = self.center_odometer = None
        self.rocking = None
        self.episode = None           # (start, yaw at start, odometer at start)
        self.late_checked = None
        self.late_suspect = None      # (centring time, when to look again) after one fast reading
        self.stop_values = {}

    def prompt(self, now=None):
        if self.phase == "done":
            return "lookDone" if self.complete else "halt"
        return LOOK_HEADSET.get(self.phase, "halt")

    def pose(self, stamp, value, now):
        if isinstance(value, tuple):
            pitch, yaw = value
            if self.phase not in ("settle", "done", "end"):
                self.head_yaw, self.head_yaw_at = yaw, stamp
                self.yaw_poses.append([now, yaw])
            value = pitch
        super().pose(stamp, value, now)

    def target(self):
        if self.head_yaw is None:
            return 0.
        if self.pan:
            head = max(-PAN_HEAD_LIMIT, min(PAN_HEAD_LIMIT, self.head_yaw/10))
            return head + self.yaw_lead()
        return max(-HEAD_LIMIT, min(HEAD_LIMIT, self.head_yaw/10))

    def yaw_lead(self):
        """Head yaw rate over the newest 0.1 s times the run's lead, clamped (as pitch)."""
        poses = self.yaw_poses
        if len(poses) < 2 or not self.lead:
            return 0.
        t1, y1 = poses[-1]
        for t0, y0 in reversed(poses[:-1]):
            if t1 - t0 >= .1:
                rate = (y1 - y0)/10/(t1 - t0)
                return max(-follow.LEAD_CLAMP, min(follow.LEAD_CLAMP, rate*self.lead))
        return 0.

    def tick(self, now, watch):
        before = self.phase
        super().tick(now, watch)
        if self.phase != before and self.phase == "center":
            self.yaw.reset(now)
            self.zeroed = True
            self.center_at, self.center_odometer = now, odometer(watch)
        if self.phase != before and self.phase == "follow" and self.center_at is not None:
            rise = counted(self.center_odometer, odometer(watch))
            self.rocking = max(0., rise)/max(now-self.center_at, 1e-9) if rise is not None else None
        if self.phase == "follow":
            if self.pan:
                self._pan_yaw(now)
            self._turn_stops(now, watch)

    def _pan_yaw(self, now):
        """No drift: a broken picture chain re-anchors to the model; otherwise a slow pull."""
        yaw, model = self.yaw, self.turn.model(now - PICTURE_AGE)
        if len(yaw.breaks) > self.breaks_seen:
            self.breaks_seen = len(yaw.breaks)
            self.reanchors += 1
            yaw.value = model
        elif self.last_pull is not None:
            dt = max(0., now - self.last_pull)
            yaw.value += (model - yaw.value)*min(1., dt/PAN_PULL)
        self.last_pull = now

    def request(self, now):
        k = super().request(now)
        stamp = self.head_yaw_at
        allowed = (k is not None and self.phase == "follow" and not self.reason and not self.lost
                   and not self.gap and stamp is not None and 0 <= now-stamp <= POSE_LIMIT)
        if self.pan:
            if k is None or self.reason or self.phase in ("settle", "done"):
                mode = "stop"
            elif self.phase == "follow" and allowed:
                mode = "follow"
            elif self.phase == "follow" and self.gap:
                mode = "hold"
            else:
                mode = "ramp"             # pose lost, end of following: back to centre gently
            self.offset = self.turn.step(now, self.target(), self.yaw, mode=mode)
            return k
        self.offset = self.turn.step(now, self.target(), self.yaw, allowed)
        return k

    def halt(self, now, reason, **values):
        self.stop_values = dict(values, reason=reason)
        self.stop(now, reason)
        self.offset = self.turn.centre(now)

    def _turn_stops(self, now, watch):
        yaw, turn = self.yaw, self.turn
        if abs(yaw.value) > YAW_STOP:
            self.halt(now, f"Camera turned beyond {YAW_STOP:.0f} degrees", yaw_deg=round(yaw.value, 1))
            return
        body = yaw.value - turn.model(now) if self.combo else yaw.value
        if turn.offset and self.episode is None:
            self.episode = [now, body, odometer(watch), 0.]
        if (not self.pan and turn.centred_at is not None and self.late_checked != turn.centred_at
                and not turn.offset):     # PAN springs back at centre by design
            due = LATE_AT if self.late_suspect is None else self.late_suspect[1]
            if now - turn.centred_at >= due:
                rate = None if yaw.blind(now) else yaw.rate()
                if self.combo:
                    # The camera turns with the head pan too, and the pan keeps moving after the
                    # wheels centre (21:27: two false stops). Judge the body: camera minus pan,
                    # the pan taken when the pictures were (they arrive about 0.2 s late: 23:04
                    # and 23:05, two false stops while looking around).
                    seen = now - PICTURE_AGE
                    pan_rate = (turn.model(seen) - turn.model(seen - PAN_RATE_S))/PAN_RATE_S
                    pan_now = (turn.model(now) - turn.model(now - PAN_RATE_S))/PAN_RATE_S
                    busy = (max(abs(pan_rate), abs(pan_now)) > PAN_BUSY_DEG_S
                            and now - turn.centred_at < LATE_WAIT)
                    rate = None if rate is None or busy else rate - pan_rate
                    if not busy:                  # else check again once the head pan settles
                        self.late_checked = turn.centred_at
                else:
                    self.late_checked = turn.centred_at
                if rate is not None and abs(rate) > LATE_RATE:
                    first = self.late_suspect is None or self.late_suspect[0] != turn.centred_at
                    if first and self.combo:
                        # One reading can be a coast or a picture match; a real runaway is still
                        # turning LATE_CONFIRM later. Look again then.
                        self.late_suspect = (turn.centred_at, now - turn.centred_at + LATE_CONFIRM)
                        self.late_checked = None
                        return
                    self.halt(now, f"Still turning {rate:+.1f} deg/s {now - turn.centred_at:.1f} s"
                              " after centring", rate_deg_s=round(rate, 1))
                    return
                self.late_suspect = None
        if self.episode is not None:
            start, yaw0, odo0, farthest = self.episode
            if not turn.offset and turn.centred_at is not None and now - turn.centred_at > LATE_AT:
                self.episode = None
                return
            # The body's own turn (COMBO: camera less the pan, which unwinds while the wheels turn
            # and kept the camera still at 22:11: a false stop), the farthest it got this episode,
            # and only on a fresh picture: a held or blurred one cannot say the body did not turn.
            fresh = not yaw.blind(now) and yaw.last_good is not None and now - yaw.last_good < FRESH_S
            if fresh:
                farthest = self.episode[3] = max(farthest, abs(body - yaw0))
            rise = counted(odo0, odometer(watch))
            allowance = FORWARD + (self.rocking or 0.)*(now-start)
            if fresh and rise is not None and rise > allowance and farthest < STILL:
                self.halt(now, "Beni moved instead of turning", rise_m=round(rise, 3),
                          turned_deg=round(body-yaw0, 2))


# ---- pictures --------------------------------------------------------------------------------
class LookSender(view.Sender):
    """standing_view's sender with bpt2 tags: the picture's camera yaw added."""

    def __init__(self, handset, focal):
        super().__init__(handset, focal)
        self.yaw, self.flags = 0, 0
        self.extra = 0                # FPV: look paused, obstacle block off, gear 1 (Beni Nod 7)
        self.yaw_tags = []
        self.held = 0

    def tag(self, number, up, now, flags=0):
        ms = int(now*1000) & 0xFFFFFFFF
        return self._sign(TAG.pack(b"bpt2", number, up, self.yaw, ms, self.focal,
                                   flags | self.flags | self.extra))

    def send_look(self, sock, jpeg, arrived, up, yaw, held, now):
        self.yaw = max(-18000, min(18000, yaw))
        self.flags = FLAG_YAW_HELD if held else 0
        try:
            sent = self.send(sock, jpeg, arrived, up, now)
        finally:
            self.flags = 0
        if sent:
            self.yaw_tags.append(self.yaw)
            self.held += held
        return sent


class LookLink(view.ViewLink):
    """The view link with the look allowlist; each heartbeat carries the turn offset of now."""

    def __init__(self, send, identity, watch, transport, media, video, frames, offset):
        super().__init__(send, identity, watch, transport, media, video)
        self.frames = frames
        self.offset = offset
        self.closing = False
        self.turn_sent = Counter()
        self.turn_log = []            # (Mac time, offset) of every heartbeat sent

    def _send(self, k):
        ucp = self.core.ucp
        if not self.ready or ucp.hb_payload is not None:
            raise Stop("Unexpected control state")
        off = 0 if self.closing else self.offset()
        frame = self.frames.get((k, off))
        if frame is None:
            raise Stop("Unexpected control state")
        self._word(frame)
        try:
            ucp.hb_payload = lambda: frame
            ucp.ack()
            self.sent[k] += 1
            self.turn_sent[off] += 1
            self.turn_log.append((time.monotonic(), off))
        finally:
            ucp.hb_payload = None

    def close(self):
        self.closing = True           # level requests on close never carry a turn
        super().close()


class LookRunner(view.ViewRunner):
    def __init__(self, handset, trial, watch, sock, make_link, video, lag, focal,
                 clock=time.monotonic):
        super().__init__(handset, trial, watch, sock, make_link, video, lag, focal, clock)
        self.sender = LookSender(handset, focal)

    def _pictures(self, now):
        self.video.start()
        self.pitch.update()
        picture = self.video.newest()
        trial = self.trial
        if self.handset.peer is None or trial.phase not in view.PICTURE_PHASES:
            return
        if self.started is None:
            self.started = now
        if picture is not None:
            arrived, jpeg, *rest = picture
            value, held = rest[0] if rest and rest[0] is not None else (trial.yaw.value, True)
            yaw = round(value*100) if trial.zeroed else 0
            up = self.pitch.camera_up(arrived, self.lag)
            flags = getattr(trial, "tag_flags", None)
            self.sender.extra = flags(now) if flags else 0
            self.sender.send_look(self.sock, jpeg, arrived, up, yaw, held, now)
        last = self.video.arrivals[-1] if self.video.arrivals else self.started
        if now - max(last, self.started) >= view.NO_PICTURE and now >= self.notice_at:
            self.notice_at = now + view.NOTICE_EVERY
            self.sender.notice(self.sock, now)


# ---- prompt ----------------------------------------------------------------------------------
KEYWORDS = dict(RATE=("deg_s_per_count", float, .01, 1.), DEAD=("dead_counts", int, 0, 150),
                MIN=("min_counts", int, 10, 160), SIGN=("sign", int, -1, 1),
                DELAY=("delay", float, 0., .6))
CONTROL = dict(KP=(float, .5, 8.), MAX=(float, 5., RATE_CEILING))


def options(answer):
    """(wheels wanted, pan slew or None) from a HEADLOOK line. WHEELS, or any wheel setting
    (CH1, CH2, RATE=, DEAD=, MIN=, SIGN=, DELAY=, KP=, MAX=), chooses the wheel controller."""
    words_ = answer.strip().upper().split()[1:]
    wheels = any(w == "WHEELS" or w in ("CH1", "CH2") or w.partition("=")[0] in {**KEYWORDS, **CONTROL}
                 for w in words_)
    slew = None
    for w in words_:
        if w.startswith("SLEW="):
            try:
                slew = int(w[5:])
            except ValueError:
                raise Stop("SLEW must be a whole number") from None
            if not 1 <= slew <= 20:
                raise Stop("SLEW must be 1 to 20")
    return wheels, slew


def parse(answer):
    """HEADLOOK [LONG] [lead gain lag focal] [WHEELS] [SLEW=] [CH1|CH2] [NOTURN] [RATE= DEAD= MIN=
    SIGN= DELAY= KP= MAX=]. Returns (long, lead, gain, lag, focal, calibration, turning, kp,
    rate max); with WHEELS the calibration starts from TURN 1's numbers."""
    words_ = answer.strip().upper().split()
    if not words_ or words_[0] != "HEADLOOK":
        raise Stop("Cancelled")
    plain, values, control, turning = [], {}, dict(KP=KP, MAX=RATE_MAX), True
    if "WHEELS" in words_:
        values.update(WHEELS_DEFAULTS)
    for word in words_[1:]:
        if word in ("WHEELS", "PAN", "COMBO") or word.startswith("SLEW="):
            continue
        if word in ("CH1", "CH2"):
            values["channel"] = int(word[2])
        elif word == "NOTURN":
            turning = False
        elif "=" in word:
            key, _, text = word.partition("=")
            if key in KEYWORDS:
                name, kind, low, high = KEYWORDS[key]
            elif key in CONTROL:
                name, (kind, low, high) = key, CONTROL[key]
            else:
                raise Stop(f"Unknown setting {key}")
            try:
                value = kind(text)
            except ValueError:
                raise Stop(f"{key} must be a number") from None
            if not low <= value <= high or (key == "SIGN" and value == 0):
                raise Stop(f"{key} must be {low} to {high}")
            if key in CONTROL:
                control[key] = value
            else:
                values[name] = value
        else:
            plain.append(word)
    long, lead, gain, lag, focal = view.parse(" ".join(["HEADVIEW"] + plain))
    try:
        cal = Calibration(**values)
    except ValueError as exc:
        raise Stop(f"Turn settings rejected: {exc}") from None
    return long, lead, gain, lag, focal, cal, turning, control["KP"], control["MAX"]


# ---- report ----------------------------------------------------------------------------------
def resample(series, times):
    """Value of a (t, value) series held from each sample, at each time; None before the first."""
    out, i = [], 0
    for t in times:
        while i < len(series) and series[i][0] <= t:
            i += 1
        out.append(series[i-1][1] if i else None)
    return out


def _pan_counts(link):
    out = {}
    for k, v in (link.turn_sent.items() if link else ()):
        b = k[1] if isinstance(k, tuple) else 0
        out[str(b)] = out.get(str(b), 0) + v
    return dict(sorted(out.items(), key=lambda kv: int(kv[0])))


def head_peak_rate(poses, span=.1):
    """Fastest head yaw turn in deg/s over span seconds, from (Mac time, tenths) poses."""
    best, j = 0., 0
    for i, (t, y) in enumerate(poses):
        while j < i and t - poses[j][0] > span:
            j += 1
        if j < i and t - poses[j][0] >= span/2:
            best = max(best, abs(y - poses[j][1])/10/(t - poses[j][0]))
    return round(best, 1) if poses else None


def yaw_tracking(trial, start, end, step=.05, longest=1.5):
    """Head yaw target against camera yaw: correlation, slope and error at the best lag."""
    if start is None or end is None or end - start < 2:
        return None
    heads = [(t, max(-HEAD_LIMIT, min(HEAD_LIMIT, y/10))) for t, y in trial.yaw_poses]
    cams = [(t, y) for t, y, *_ in trial.yaw.series]
    times = [start + i*step for i in range(int((end-start)/step))]
    head = resample(heads, times)
    best = None
    for n in range(int(longest/step)+1):
        lag = n*step
        cam = resample(cams, [t+lag for t in times])
        pairs = [(h, c) for h, c, t in zip(head, cam, times) if h is not None and c is not None
                 and t+lag <= end]
        if len(pairs) < 20:
            continue
        hs, cs = [p[0] for p in pairs], [p[1] for p in pairs]
        try:
            r = statistics.correlation(hs, cs)
            slope = statistics.linear_regression(hs, cs).slope
        except statistics.StatisticsError:
            continue
        rms = math.sqrt(sum((h-c)**2 for h, c in pairs)/len(pairs))
        if best is None or r > best[0]:
            best = (r, lag, slope, rms)
    if best is None:
        return dict(points=len(times))
    return dict(best_lag_ms=round(best[1]*1000), correlation=round(best[0], 3),
                slope=round(best[2], 3), rms_error_deg=round(best[3], 2), points=len(times))


class LookView(view.View):
    title = "Headset look"
    scope = "headset standing look"
    prefix = "Beni-headlook-"
    question = ("\nType HEADLOOK when Beni is standing with Pilot closed, or Return to cancel"
                " (HEADLOOK NOTURN: up and down only; HEADLOOK CH1 RATE=0.1 MIN=40 SIGN=1 sets"
                " the turn) > ")

    def __init__(self, folder):
        super().__init__(folder)
        self.cal = Calibration()
        self.table = None             # COMBO: the head pan table beside the wheel calibration
        self.mode, self.why = "WHEELS", ""
        self.turning = True
        self.kp, self.rate_max = KP, RATE_MAX
        self.trial = None
        self.frames = None

    def intro(self):
        return [
            "Look around in Beni Nod: up and down tilts a standing Beni. Left and right uses Beni's",
            "head pan for small looks and turns the whole robot for big ones (HEADLOOK WHEELS: body",
            "only; HEADLOOK PAN: head pan only, about 8 degrees).",
            "Beni Nod shows Beni's camera on a panel fixed in the room, turned and tilted as Beni",
            "was for each picture, so the scene stays still while Beni catches up.",
            "Beni on a clear, level, hard floor, two metres free on every side, tape by each wheel.",
            "Something with texture in front of the camera. Nobody near the wheels.",
            "In Pilot: Camera Manual, separate steering, low gear, default height. Stand Beni up,",
            "then close Pilot fully. Keep the phone in your hand.",
            "Join the Mac and Vision Pro to Beni Wi-Fi. Open Beni Nod. No camera request.",
            "The Mac never asks Beni to drive forward or back, jump or change height.",
            "Return here or Stop in the headset ends: the turn is centred at once, Beni is brought",
            "back to level, then let go. Type SIT afterwards to fold Beni.",
        ]

    def parse(self, answer):
        (long, lead, gain, self.lag, self.focal, self.cal, self.turning, self.kp,
         self.rate_max) = parse(answer)
        wheels, slew = options(answer)
        typed = any(w.split("=")[0] in KEYWORDS for w in answer.upper().split() if "=" in w)
        said = answer.upper().split()
        self.table = None
        if wheels:
            self.mode, self.why = "WHEELS", "WHEELS chosen at the prompt."
            if not typed:
                self._wheels(answer)
            return long, lead, gain
        if "PAN" in said:
            mode, pan, why = load_calibration(self.folder)
            if pan is None:
                pan = PanCalibration(source="default (HOLD found no head angle)")
            if slew:
                pan.slew = slew
            self.mode, self.cal, self.why = "PAN", pan, "PAN chosen at the prompt. " + why
            return long, lead, gain
        if not self.turning:
            self.mode, self.why = "WHEELS", ""
            self._wheels(answer)
            return long, lead, gain
        from .standing_combo import pan_table
        self.mode, self.why = "COMBO", "Head pan and wheels together (HEADLOOK WHEELS or PAN for one)."
        self._wheels(answer)
        self.table = pan_table(self.folder)
        if slew:
            self.table.slew = slew
        return long, lead, gain

    def _wheels(self, answer):
        self.cal, why = wheels_calibration(self.folder, gear=getattr(self, "turn_gear", 1))
        self.why = (self.why + " " + why).strip()
        if "MAX=" not in answer.upper():
            self.rate_max = min(RATE_CEILING, max(RATE_MAX, self.cal.top_rate))

    def settings(self):
        if not self.turning:
            turn = "Left/right off (NOTURN)."
        elif self.mode == "PAN":
            turn = f"Left/right: head PAN on ch2: {self.cal.as_dict()}. {self.why}"
        elif self.mode == "COMBO":
            turn = (f"Left/right: COMBO, head pan on ch2 {self.table.as_dict()} and wheels on ch1"
                    f" {self.cal.as_dict()}, KP {self.kp}, max {self.rate_max} deg/s. {self.why}")
        else:
            turn = (f"Left/right: WHEELS on ch{self.cal.channel}: {self.cal.as_dict()}, KP {self.kp},"
                    f" max {self.rate_max} deg/s. {self.why}")
        return super().settings() + " " + turn

    def offsets(self):
        return self.cal.offsets() if self.turning else (0,)


    def audit(self, media):
        self.frames = self._words(media)

    def _words(self, media):
        if self.mode == "COMBO" and self.table is not None:
            from .standing_combo import ComboWords
            return ComboWords(media, self.cal.offsets(), self.table.offsets(), FOLLOW_STEPS)
        return look_words(media, self.cal.channel, self.offsets())

    def make_headset(self, key):
        return Headset(key, look=True)

    def make_trial(self, lead, gain):
        self.trial = LookFollow(lead=lead, gain=gain, cal=self.cal, turning=self.turning,
                                kp=self.kp, rate_max=self.rate_max,
                                pan_table=self.table if self.mode == "COMBO" else None)
        return self.trial

    def link(self, send, identity, watch, runtime):
        frames = self.frames or self._words(runtime[1])
        trial = self.trial
        return LookLink(send, identity, watch, *runtime, self.video, frames, lambda: trial.offset)

    def runner(self, handset, trial, watch, sock, make_link):
        self.trial = trial
        log = self.folder / f"{self.prefix}{self.stamp}-decoder.log"
        self.video = view.Video(lambda: vm.LiveDecoder(log, jpeg=True, on_shift=trial.yaw.add))
        self._watch_gc()
        return getattr(self, "runner_class", LookRunner)(handset, trial, watch, sock, make_link,
                                                          self.video, self.lag, self.focal)

    def report(self, runner, watch, trial):
        out = super().report(runner, watch, trial)
        try:
            out["look"] = look_report(runner, trial)
        except Exception as exc:                  # the rest of the report is still written
            out["look"] = dict(error=type(exc).__name__)
        return out

    def summary(self, report):
        super().summary(report)
        look = report.get("look") or {}
        print(f"Turn: {look.get('turn')}")
        print(f"Camera yaw {look.get('camera_yaw')}. Yaw tracking {look.get('yaw_tracking')}.")
        print(f"Head yaw {look.get('head_yaw_deg')}. Yaw tags {look.get('tag_yaw_hundredths')}."
              f" Stop values {look.get('stop_values')}.")


def look_report(runner, trial):
    turn, yaw = trial.turn, trial.yaw
    start, end = trial.follow_at, trial.follow_end or time.monotonic()
    link = runner.link
    origin = trial.began or 0.
    heads = [y/10 for _, y in trial.yaw_poses]
    values = [v for _, v, *_ in yaw.series]
    sender = runner.sender
    combo = getattr(trial, "combo", False)
    minutes = max((end - start)/60, 1e-9) if start else None
    pan_deg, wheel_deg = turn.motion(end) if combo else (None, None)
    return dict(
        mode="COMBO" if combo else "PAN" if trial.pan else "WHEELS",
        combo=dict(pan=turn.table.as_dict(), pan_motion_deg=pan_deg, wheel_motion_deg=wheel_deg,
                   pan_share=(round(pan_deg/(pan_deg + wheel_deg), 3) if pan_deg + wheel_deg else None),
                   wheel_starts_per_min=round(turn.entries/minutes, 1) if minutes else None,
                   pan_clamped_heartbeats=turn.clamped,
                   pan_offsets_sent=_pan_counts(link)) if combo else None,
        calibration=trial.cal.as_dict(), turning_enabled=turn.enabled, kp=getattr(turn, "kp", None),
        rate_max_deg_s=getattr(turn, "rate_max", None), start_deg=START_DEG, stop_deg=STOP_DEG,
        pan=dict(clamped_heartbeats=turn.clamped, reanchors=trial.reanchors,
                 dead_band=[PAN_START, PAN_STOP], pull_s=PAN_PULL) if trial.pan else None,
        head_limit_deg=HEAD_LIMIT, picture_age_s=PICTURE_AGE, blind_s=BLIND,
        limits=dict(yaw_stop_deg=YAW_STOP, late_rate_deg_s=LATE_RATE, late_at_s=LATE_AT,
                    forward_m=FORWARD, still_deg=STILL),
        turn=dict(
            offsets_sent={str(k): v for k, v in sorted(link.turn_sent.items(), key=lambda kv: str(kv[0]))}
            if link else {},
            seconds_turning=round(turn.seconds_turning(end), 2), dead_band_entries=turn.entries,
            blind_holds=turn.blind_holds, changes=len(turn.log)-1,
            largest_offset=max((abs(o) for _, o in turn.log), default=0),
            rate_limited_share=(round(turn.limited/turn.steps, 3) if getattr(turn, "steps", 0) else None),
            at_cap_share=(round(sum(v for k, v in link.turn_sent.items()
                                    if abs(k[0] if isinstance(k, tuple) else k) >= trial.cal.highest)
                                / max(1, sum(link.turn_sent.values())), 3)
                          if link and not trial.pan else None),
            top_rate_deg_s=round(trial.cal.top_rate, 1) if not trial.pan else None,
            rise_deg_s_per_s=(round(trial.cal.top_rate/(trial.cal.highest/trial.cal.slew_counts*PERIOD), 1)
                              if not trial.pan else None),
            head_peak_rate_deg_s=head_peak_rate(trial.yaw_poses)),
        offset_log_ms=[[round((t-origin)*1000), o] for t, o in turn.log[1:2000]],
        estimates_ms=[[round((t-origin)*1000), a, b, o] for t, a, b, o in turn.estimates[::5][:4000]],
        camera_yaw=dict(min=round(min(values), 2), max=round(max(values), 2),
                        end=round(yaw.value, 2)) if values else None,
        picture_breaks=len(yaw.breaks), low_quality=yaw.low, rocking_m_s=trial.rocking,
        head_yaw_deg=dict(min=min(heads), max=max(heads)) if heads else None,
        yaw_tracking=yaw_tracking(trial, start, end),
        tag_yaw_hundredths=(dict(min=min(sender.yaw_tags), max=max(sender.yaw_tags))
                            if sender.yaw_tags else None),
        tags_yaw_held=sender.held, stop_values=trial.stop_values,
        yaw_ms=[[round((t-origin)*1000), round(v, 3), round(q, 3)]
                for t, v, _, _, q in yaw.series[::3][:6000]])


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        folder = Path(sys.argv[1])
        follow.run(folder, LookView(folder))
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (Stop, follow.HeadsetStop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)
    finally:
        print("Fold Beni in Pilot, then rejoin normal Wi-Fi.")
