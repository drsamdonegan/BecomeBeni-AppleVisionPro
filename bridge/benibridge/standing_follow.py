"""Attended standing nod driven by the wearer's head pitch in Beni Pan.

Beni must already be standing, stood up by the owner in Pilot. Only the pitch
channel can leave centre, through the same 33 audited words as standing_nod.
The Mac never asks Beni to stand, fold, pause, drive, turn, roll, change
height, jump or flip. Never loaded by the preview, folded pan or driving bridge.
"""
from __future__ import annotations

import bisect
import contextlib
import ipaddress
import json
import math
import os
from pathlib import Path
import secrets
import select
import signal
import socket
import statistics
import sys
import time

from . import paired, paired_runtime, pilot
from .pan_key import load_key, short_key
from .pan_trial import Headset, PORT, POSE_LIMIT, Stop as HeadsetStop
from .receive_timing import ArrivalClock
from .standing_nod import (CENTRE, MODES, PERIOD, RAMP, SETTLE, StandingLink, Stop, Watch,
                           analyse as nod_analyse, words)

ASK = .025            # seconds between headset challenges, as folded pan
FAST_ASK = .0125      # while holding and following, as folded pan with video
CHECK = 12.0          # seconds for a steady standing status before anything is sent
CENTER = 3.0          # level requests only, before following
FOLLOW = 120.0        # seconds of head following
# Aim for the most immediate response possible.
ENGAGE = 5            # tenths of a degree of head pitch to start following
RELEASE = 2.5         # tenths of a degree below which following releases
DELAY_LIMIT = .075    # seconds a robot packet may wait in the socket
# CENTRE 19:01 and NOD 16:27: reported pitch is about -0.37 deg per count from level at k=+4.
NEUTRAL = 4           # counts above centre that read level
# RANGE 20 December 15:38: -0.355 deg per count, linear to +-31, no saturation.
DEG_PER_COUNT = .355  # camera-up degrees per count above NEUTRAL
# No limit on how far or how fast the head moves.
# Head data never stops the run. Beni's whole pitch channel, clamped at its ends.
FOLLOW_STEPS = CENTRE  # 31: counts either way while following, ch3 0..62
GAIN = 1.0            # camera-up degrees wanted per degree of head pitch, 0.3 to 1.2 per run
GAIN_RANGE = (.3, 1.2)
# Beni's own movement resumes (ego_active 1) about 2 s after the request last changed,
# even at a constant non-zero request. A one-count step keeps the Mac in charge.
DITHER = 1.0          # seconds a count may stay unchanged in center and follow
# 20 December 14:24: head to body lag about 450 ms, of which about 300 ms was the 60 ms ramp.
FOLLOW_STEP = 16      # counts per heartbeat while following; center, end and stops keep RAMP
# Beni took about 150-200 ms to answer a request. Predict the head that far ahead.
LEAD = .2             # seconds of head-rate prediction, 0 to LEAD_MAX (0.15 left 260 ms request to pitch)
LEAD_MAX = .3
LEAD_CLAMP = 8.       # degrees, largest prediction added to the head pitch
RATE_WINDOW = .120    # seconds of poses for the head rate
RATE_SPAN = .020      # the poses in the window must span at least this
RATE_DECAY = .100     # seconds, time constant of the kept rate when no fit is possible
RECKON_LIMIT = .25    # seconds, longest dead-reckoning ahead of the last pose
RATE_LIMIT = 300.     # degrees a second, largest head rate used for prediction
# Poses arrived every 26 ms (median) with regular gaps up to 120 ms. During follow a pose
# older than POSE_LIMIT holds the current request. After GAP_LIMIT Beni returns to level
# and waits there; following resumes with the next pose. Only SILENT ends the run.
GAP_LIMIT = .40       # seconds without a pose before Beni returns to level and waits
SILENT = 10.          # seconds without a pose before the run ends

HINT = ("The headset stopped before answering. Check the code was entered in Beni Nod"
        " (title NOD · STANDING), not Beni Pan.")

# Mac phase -> headset phase. A stop is "halt", which every Beni Pan build rejects.
HEADSET = dict(wait="nodWait", check="nodCheck", center="nodCenter", follow="nodFollow",
               end="nodEnd")
PROMPTS = {
    "check": "Reading status. Nothing sent yet.",
    "center": "Level requests only. Keep your head level.",
    "follow": "Following head pitch. Look gently up or down.",
    "end": "Returning to level.",
    "settle": "Stopped. Level requests, then letting go.",
}


def counts(x):
    """Round half away from zero."""
    return int(math.copysign(math.floor(abs(x)+.5), x))


def target(tenths, engaged, gain=GAIN):
    """Pitch counts for a head pitch in tenths of a degree, up positive, with hysteresis.

    Continuous at the deadband edge: the wanted camera angle counts from ENGAGE."""
    p = tenths/10
    if engaged and abs(p) < RELEASE/10:
        engaged = False
    elif not engaged and abs(p) >= ENGAGE/10:
        engaged = True
    if not engaged:
        return NEUTRAL, False
    wanted = math.copysign(gain*max(0., abs(p)-ENGAGE/10), p)
    return max(-FOLLOW_STEPS, min(FOLLOW_STEPS, NEUTRAL + counts(wanted/DEG_PER_COUNT))), True


def head_rate(recent):
    """Least-squares head pitch rate in degrees a second from (stamp, degrees) poses.

    None when there are fewer than 3 poses or they span less than RATE_SPAN."""
    if len(recent) < 3 or recent[-1][0]-recent[0][0] < RATE_SPAN:
        return None
    t0 = recent[0][0]
    xs = [r[0]-t0 for r in recent]
    ys = [r[1] for r in recent]
    mx, my = sum(xs)/len(xs), sum(ys)/len(ys)
    den = sum((x-mx)**2 for x in xs)
    if den <= 0:
        return None
    rate = sum((x-mx)*(y-my) for x, y in zip(xs, ys))/den
    return max(-RATE_LIMIT, min(RATE_LIMIT, rate))


def predict(p, rate, lead):
    """Head pitch in degrees predicted lead seconds ahead, the addition clamped."""
    return p + max(-LEAD_CLAMP, min(LEAD_CLAMP, lead*rate))


class Follow:
    """Head pitch picks a target. Status and time can end following, never start or enlarge it."""

    def __init__(self, follow=FOLLOW, lead=LEAD, gain=GAIN):
        if not 0 <= lead <= LEAD_MAX:
            raise ValueError("Lead must be 0 to 0.3 seconds")
        if not GAIN_RANGE[0] <= gain <= GAIN_RANGE[1]:
            raise ValueError("Gain must be 0.3 to 1.2")
        self.follow = follow
        self.lead = lead
        self.gain = gain
        self.rate_at = None
        self.sent_log = []            # (Mac time, k) of every heartbeat sent, from the link
        self.recent = []              # (stamp, degrees) within RATE_WINDOW
        self.rate = self.predicted = 0.
        self.phase = "wait"
        self.began = self.started = None
        self.reason = None
        self.complete = False
        self.events = []
        self.poses = []
        self.head = self.head_at = None
        self.engaged = False
        self.goal = 0
        self.k = 0
        self.moved = None
        self.dither = False
        self.toggles = 0
        self.follow_at = self.follow_end = None
        self.gap_holds = 0            # times following held its request for a late pose
        self.longest_gap = 0.         # seconds, longest pose gap while following
        self.gap = False
        self.lost = False             # no pose for GAP_LIMIT: level and wait
        self.lost_at = None
        self.neutral_waits = 0
        self.neutral_time = 0.
        self.hold_answers = 0         # headset answers "nhold": tracking unavailable

    def note(self, now, text):
        self.events.append([round((now-self.began)*1000) if self.began is not None else 0, text])

    def prompt(self, now=None):
        if self.phase == "done":
            return "nodDone" if self.complete else "halt"
        return HEADSET.get(self.phase, "halt")

    def stop(self, now, reason):
        if self.phase in ("settle", "done"):
            return
        self.reason = self.reason or reason
        self.note(now, "stopped: " + reason)
        if self.follow_at is not None and self.follow_end is None:
            self.follow_end = now
        if self.phase in ("wait", "check"):
            self.phase = "done"    # nothing was sent, so there is nothing to level
        else:
            self.phase, self.started, self.goal = "settle", now, 0

    def pose(self, stamp, value, now):
        """One accepted headset answer: the Mac time of its challenge and pitch in tenths."""
        if value is None:
            if self.phase != "wait" and getattr(self, "disarm_ends", True):
                self.stop(now, "Headset disarmed")
            elif self.phase != "wait":
                self.hold_answers += 1  # BecomeBeni reopened or not begun: hold, keep Beni's session
            return
        if self.phase in ("settle", "done", "end"):
            return
        if value == "hold":
            self.hold_answers += 1     # not a pose: the gap rules below apply
            return
        if self.phase == "wait":
            self.phase = "check"
            self.note(now, "headset began")
        if self.lost:
            self.lost = False
            self.neutral_time += now-self.lost_at
            self.recent, self.engaged, self.rate = [], False, 0.
            self.note(now, "head tracking returned")
        self.head, self.head_at = value, stamp
        self.recent = [r for r in self.recent if stamp-r[0] <= RATE_WINDOW] + [(stamp, value/10)]
        rate = head_rate(self.recent)
        if rate is None:
            # Keep the last rate through the headset's ~100 ms batch gaps, fading it out.
            if self.rate_at is not None:
                self.rate *= math.exp(-max(0., stamp-self.rate_at)/RATE_DECAY)
        else:
            self.rate = rate
        self.rate_at = stamp
        self.predicted = predict(value/10, self.rate, self.lead)
        if self.phase == "follow":
            self.goal, self.engaged = self.aim(now)
        self.poses.append([now, value, self.goal, self.k, round(self.rate, 1),
                           round(self.predicted, 2)])

    def aim(self, now):
        """Dead-reckoned target: last pose plus rate times (pose age + lead), at most 0.25 s."""
        age = min(max(0., now-self.head_at), POSE_LIMIT)   # frozen once the pose is stale
        ahead = max(-LEAD_CLAMP, min(LEAD_CLAMP, self.rate*min(age+self.lead, RECKON_LIMIT)))
        return target(round((self.head/10 + ahead)*10), self.engaged, self.gain)

    def tick(self, now, watch):
        if self.began is None:
            self.began = now
        if self.phase in ("wait", "done"):
            return
        if self.phase == "check":
            if watch.steady(now):
                self.phase, self.started, self.moved = "center", now, now   # first word is 0
                self.note(now, "status steady, level heartbeats begin")
            elif now-self.began > CHECK:
                self.stop(now, watch.problem(now) or "Beni was not standing and steady")
            return
        watch.allow_ego = True
        issue = watch.problem(now)
        if issue:
            self.stop(now, issue)
        elif self.phase in ("center", "follow"):
            age = now-(self.head_at if self.head_at is not None else self.started)
            if age > getattr(self, "silent", SILENT) or age < 0:
                self.stop(now, "Headset silent")
            elif self.phase == "follow":
                late = POSE_LIMIT < age <= GAP_LIMIT
                if late and not self.gap:
                    self.gap_holds += 1
                self.gap = late
                self.longest_gap = max(self.longest_gap, age)
                if age > GAP_LIMIT and not self.lost:
                    self.lost, self.lost_at = True, now
                    self.neutral_waits += 1
                    self.note(now, "no head pose: level and wait")
        if self.phase == "center" and now-self.started >= CENTER:
            self.phase, self.started, self.engaged, self.goal = "follow", now, False, NEUTRAL
            self.follow_at = now
            self.note(now, "following")
        elif self.phase == "follow" and now-self.started >= self.follow:
            self.phase, self.started, self.goal = "end", now, 0
            self.follow_end = now
            self.note(now, "follow time ended")
        if self.phase != "follow" and self.lost:
            self.lost = False
            self.neutral_time += now-self.lost_at
        elif self.phase in ("end", "settle"):
            if self.k:
                self.started = now     # level time counts once the request is level
            elif now-self.started >= SETTLE:
                if self.phase == "end" and not self.reason:
                    self.complete = True
                    self.note(now, "sequence finished")
                self.phase = "done"

    def request(self, now):
        """Pitch counts for this heartbeat, or None while nothing may be sent. One count per RAMP.

        Center holds NEUTRAL, follow the head target, end and settle 0. While holding or
        following, a count unchanged for DITHER seconds toggles a one-count offset."""
        if self.phase in ("wait", "check", "done"):
            return None
        holding = self.phase in ("center", "follow")
        if self.phase == "follow" and self.gap:
            return self.k              # late pose: hold the request, no new target or dither
        tracking = self.phase == "follow" and not self.lost
        if tracking and self.head_at is not None:
            self.goal, self.engaged = self.aim(now)     # keeps moving between poses
        frozen = self.phase == "follow" and self.lost and getattr(self, "freeze_when_lost", False)
        base = self.goal if tracking or frozen else NEUTRAL if holding else 0
        if not holding:
            self.dither = False

        def want():
            return base + ((-1 if base > -FOLLOW_STEPS else 1) if self.dither else 0)
        if (holding and self.k == want() and self.moved is not None
                and now-self.moved >= DITHER):
            self.dither = not self.dither
            self.toggles += 1
        goal = want()
        if tracking:
            # Up to FOLLOW_STEP counts a heartbeat: a full swing in about 80 ms.
            if self.k != goal and (self.moved is None or now-self.moved >= PERIOD-1e-9):
                step = min(FOLLOW_STEP, abs(goal-self.k))
                self.k += step if goal > self.k else -step
                self.moved = now
        elif self.k != goal and (self.moved is None or now-self.moved >= RAMP):
            self.k += 1 if goal > self.k else -1
            self.moved = now
        return self.k


class Runner:
    """Socket-free core: headset answers, robot datagrams and the time step."""

    def __init__(self, handset, trial, watch, make_link):
        self.handset, self.trial, self.watch = handset, trial, watch
        self.make_link = make_link
        self.link = None
        self.ask_at = 0
        self.last_phase = None
        self.rtt = handset.rtt_ms

    def head(self, data, peer, now):
        try:
            answer = self.handset.read(data, peer, now)
        except HeadsetStop as exc:
            self.trial.stop(now, str(exc))
            return
        if answer:
            self.trial.pose(answer[0], answer[1], now)

    def robot(self, data, now, waited=0.):
        if self.link is None:
            return
        if waited > DELAY_LIMIT:
            late = getattr(self.trial, "late_packet", None)
            if late is not None:
                late(now, waited)          # FPV: wheels to zero this tick, logged, no stop
            else:
                self.trial.stop(now, "Delayed robot packet")
        self.link.receive(data, now)

    def step(self, now):
        """Advance the link and return the challenge to send to the headset, if any."""
        if self.link is None and self.trial.phase == "check":
            self.link = self.make_link()
            if self.link is not None and hasattr(self.link, "log"):
                self.trial.sent_log = self.link.log
            if self.link is not None and hasattr(self.link, "word_log"):
                self.trial.word_log = self.link.word_log
        if self.link is not None:
            self.link.update(self.trial, now)
        phase = self.trial.prompt(now)
        if self.handset.peer and (now >= self.ask_at or phase != self.last_phase):
            fast = self.trial.phase in ("center", "follow")
            self.ask_at = now + (FAST_ASK if fast else ASK)
            self.last_phase = phase
            return self.handset.ask(phase, now)
        return None

    def close(self):
        if self.link is not None:
            self.link.close()


def analyse(watch, trial):
    """What the status showed. Never a calibration, limit or permission."""
    result = nod_analyse(watch, trial, False)
    for key in ("level_pitch_deg", "hold_speed_cm_s"):
        result.pop(key, None)
    origin = watch.origin or (trial.poses[0][0] if trial.poses else 0)
    centre = [r for r in watch.rows if r[1] == "center" and r[5] is not None]
    if centre:
        tail = [r[5] for r in centre if r[0] >= centre[-1][0]-2.0]
        result["level_pitch_deg"] = round(statistics.median(tail)/10, 2)
    speeds = [r[4] for r in watch.rows if r[1] == "follow" and r[4] is not None]
    result["follow_speed_cm_s"] = dict(min=min(speeds), max=max(speeds)) if speeds else None
    heights = [r[8] for r in watch.rows if r[1] == "follow" and r[8] is not None]
    result["height_before_and_during"]["follow"] = (
        dict(min=min(heights), max=max(heights)) if heights else None)
    groups = {}
    for r in watch.rows:
        if r[1] == "follow" and r[5] is not None:
            groups.setdefault(r[2], []).append(r[5])
    result["follow_pitch_by_request"] = {
        str(k): dict(readings=len(v), median_pitch_deg=round(statistics.median(v)/10, 2))
        for k, v in sorted(groups.items())}
    result["pose_columns"] = ["ms", "head_tenths", "target", "request", "rate_deg_s",
                              "predicted_deg"]
    result["poses"] = [[round((p[0]-origin)*1000), *p[1:]] for p in trial.poses]
    head = [p[1] for p in trial.poses]
    result["head_tenths"] = dict(min=min(head), max=max(head)) if head else None
    result["dither_toggles"] = trial.toggles
    result["pose_gap_holds"] = trial.gap_holds
    result["longest_pose_gap_ms"] = round(trial.longest_gap*1000)
    result["neutral_waits"] = trial.neutral_waits
    result["neutral_wait_s"] = round(trial.neutral_time, 2)
    result["headset_hold_answers"] = trial.hold_answers
    result["follow_ego_active_share"] = ego_share(watch, trial)
    result["tracking"] = tracking(watch, trial)
    result.update(heartbeat_report(watch, trial, origin))
    if trial.reason == "Stopped by headset" and not trial.poses:
        result["hint"] = HINT
    result["lead_s"] = trial.lead
    result["gain"] = trial.gain
    result["lag_ms"] = lags(watch, trial)
    result["overshoot_deg"] = overshoot(watch, trial, (result["tracking"].get("best_lag_ms") or 0)/1000)
    result["follow_pitch_rate_max_deg_s"] = pitch_rate(watch)
    result["windows"], result["reach_deg"] = windows(watch, trial)
    return result


def follow_sent(trial):
    """Heartbeats actually sent during follow, (Mac time, k)."""
    if trial.follow_at is None:
        return []
    end = trial.follow_end if getattr(trial, "follow_end", None) is not None else float("inf")
    return [(t, k) for t, k in trial.sent_log if trial.follow_at <= t < end]


def held(series, t, times=None):
    """The value most recently set at or before t (a sent heartbeat holds until the next)."""
    times = [s[0] for s in series] if times is None else times
    i = bisect.bisect_right(times, t)-1
    return series[max(i, 0)][1]


def heartbeat_report(watch, trial, origin):
    sent = follow_sent(trial)
    gaps = sorted(b[0]-a[0] for a, b in zip(sent, sent[1:]))
    stats = None
    if gaps:
        stats = dict(count=len(sent), median_ms=round(statistics.median(gaps)*1000, 1),
                     p95_ms=round(gaps[int(.95*(len(gaps)-1))]*1000, 1),
                     max_ms=round(gaps[-1]*1000, 1),
                     **{f"over_{n}_ms": sum(1 for g in gaps if g > n/1000) for n in (40, 60, 100)})
    words = getattr(trial, "word_log", None) or []
    return dict(heartbeat_interval=stats,
                sent_log=[[round((t-origin)*1000), k] for t, k in trial.sent_log],
                # Every heartbeat word as sent, at each change (8 bytes little-endian, hex):
                # ch0-ch3, roll, height, gear and bits 54-63 for any movement to be checked.
                words_sent=[[round((t-origin)*1000), w] for t, w in words])


def expected_up(k):
    return DEG_PER_COUNT*(k-NEUTRAL)


def fit(sent, camera, lag, step=.02):
    """Correlation and slope of camera-up against the sent k's expected angle lag s earlier."""
    if len(sent) < 10 or len(camera) < 10:
        return None, None
    start = max(sent[0][0]+lag, camera[0][0])
    end = min(sent[-1][0]+lag, camera[-1][0])
    grid = [start+i*step for i in range(int((end-start)/step))]
    if len(grid) < 20:
        return None, None
    st, ct = [s[0] for s in sent], [s[0] for s in camera]
    x = [expected_up(held(sent, t-lag, st)) for t in grid]
    y = [at(camera, t, ct) for t in grid]
    try:
        return statistics.correlation(x, y), statistics.linear_regression(x, y).slope
    except statistics.StatisticsError:
        return None, None


def best_fit(sent, camera, longest=.4, step=.02):
    best = None
    for n in range(int(longest/step)+1):
        c, slope = fit(sent, camera, n*step)
        if c is not None and (best is None or c > best[0]):
            best = (c, slope, n*step)
    return best


def at(series, t, times=None):
    """Linear interpolation in a time-sorted (time, value) series, held at the ends."""
    times = [s[0] for s in series] if times is None else times
    i = bisect.bisect_left(times, t)
    if i <= 0:
        return series[0][1]
    if i >= len(series):
        return series[-1][1]
    (a, va), (b, vb) = series[i-1], series[i]
    return va + (vb-va)*(t-a)/(b-a) if b > a else vb


def shift(a, b, step=.02, early=-.3, late=1.5):
    """Delay of b behind a in ms at peak correlation on a 50 Hz grid, -0.3 to 1.5 s."""
    if len(a) < 10 or len(b) < 20:
        return None
    start, end = max(a[0][0], b[0][0])+late, min(a[-1][0], b[-1][0])+early
    grid = [start+i*step for i in range(int((end-start)/step))]
    if len(grid) < 20:
        return None
    at_, bt = [s[0] for s in a], [s[0] for s in b]
    y = [at(b, t, bt) for t in grid]
    best = None
    for n in range(round(early/step), round(late/step)+1):
        x = [at(a, t-n*step, at_) for t in grid]
        try:
            c = statistics.correlation(x, y)
        except statistics.StatisticsError:
            continue
        if best is None or c > best[0]:
            best = (c, n*step)
    return round(best[1]*1000) if best else None


def follow_series(watch, trial):
    head = [(p[0], p[1]/10) for p in trial.poses
            if trial.follow_at is not None and p[0] >= trial.follow_at]
    rows = [r for r in watch.rows if r[1] == "follow"]
    request = [(r[0], r[2]) for r in rows]
    camera = [(r[0], -r[5]/10) for r in rows if r[5] is not None]
    return head, request, camera


def lags(watch, trial):
    """Head to request, request to reported pitch, head to reported pitch."""
    head, request, camera = follow_series(watch, trial)
    return dict(head_to_request=shift(head, request), request_to_pitch=shift(request, camera),
                head_to_pitch=shift(head, camera))


def overshoot(watch, trial, lag=0.):
    """Reported camera-up angle minus the sent request's angle lag s earlier, largest each way."""
    sent = follow_sent(trial)
    rows = [r for r in watch.rows if r[1] == "follow" and r[5] is not None]
    if sent:
        st = [t for t, _ in sent]
        diff = [-r[5]/10 - expected_up(held(sent, r[0]-lag, st)) for r in rows
                if r[0]-lag >= sent[0][0]]
    else:
        diff = [-r[5]/10 - expected_up(r[2]) for r in rows]
    return dict(up=round(max(diff), 2), down=round(min(diff), 2)) if diff else None


def pitch_rate(watch, apart=.05):
    """Fastest reported pitch change between status rows at least 50 ms apart."""
    rows = [(r[0], r[5]/10) for r in watch.rows if r[1] == "follow" and r[5] is not None]
    times = [t for t, _ in rows]
    rates = []
    for i, (t, v) in enumerate(rows):
        j = bisect.bisect_left(times, t+apart)
        if j < len(rows):
            rates.append(abs((rows[j][1]-v)/(rows[j][0]-t)))
    return round(max(rates), 1) if rates else None


def windows(watch, trial, width=5., fast_hz=.5):
    """Per 5 s of follow: lag and correlation, head range and frequency, camera reach."""
    sent = follow_sent(trial)
    camera = [(r[0], -r[5]/10) for r in watch.rows if r[1] == "follow" and r[5] is not None]
    head = [(p[0], p[1]/10) for p in trial.poses
            if trial.follow_at is not None and p[0] >= trial.follow_at]
    table, reach = [], {"fast": [], "slow": []}
    if not sent or not camera or not head:
        return table, None
    t, end = trial.follow_at, min(sent[-1][0], camera[-1][0])
    while t + width <= end + 1e-9:
        cam = [(tt, v) for tt, v in camera if t <= tt < t+width]
        hs = [v for tt, v in head if t <= tt < t+width]
        part = [(tt, k) for tt, k in sent if t-.5 <= tt < t+width]
        best = best_fit(part, cam) if len(cam) >= 10 else None
        crossings = sum(1 for a, b in zip(hs, hs[1:]) if a*b < 0)
        hz = crossings/(2*width)
        row = dict(start_s=round(t-trial.follow_at, 1), lag_ms=round(best[2]*1000) if best else None,
                   correlation=round(best[0], 3) if best else None,
                   head_deg=dict(min=min(hs), max=max(hs)) if hs else None, head_hz=round(hz, 2),
                   camera_up_deg=dict(min=min(v for _, v in cam), max=max(v for _, v in cam))
                   if cam else None)
        table.append(row)
        if cam:
            reach["fast" if hz >= fast_hz else "slow"].append(row["camera_up_deg"])
        t += width
    summary = {kind: (dict(up=max(r["max"] for r in rows), down=min(r["min"] for r in rows),
                           windows=len(rows)) if rows else None) for kind, rows in reach.items()}
    return table, summary


def ego_share(watch, trial):
    """Fraction of follow time with Beni's autonomous interaction flag at 1."""
    start = trial.follow_at
    end = trial.follow_end or (watch.rows[-1][0] if watch.rows else None)
    if start is None or end is None or end <= start:
        return None
    index = 2+list(MODES).index("ego_active")
    before = [m[index] for m in watch.modes if m[0] <= start]
    state, at, on = (before[-1] if before else None), start, 0.
    for m in watch.modes:
        if start < m[0] <= end:
            on += (m[0]-at) if state == 1 else 0
            state, at = m[index], m[0]
    on += (end-at) if state == 1 else 0
    return round(on/(end-start), 3)


def tracking(watch, trial):
    """Camera-up angle against the sent request's expected angle, at zero lag and best lag."""
    sent = follow_sent(trial)
    camera = [(r[0], -r[5]/10) for r in watch.rows if r[1] == "follow" and r[5] is not None]
    result = dict(samples=len(camera), correlation=None, slope=None, best_lag_ms=None,
                  best_correlation=None, best_slope=None)
    c, slope = fit(sent, camera, 0.)
    if c is not None:
        result["correlation"], result["slope"] = round(c, 3), round(slope, 3)
    best = best_fit(sent, camera)
    if best:
        result["best_correlation"], result["best_slope"] = round(best[0], 3), round(best[1], 3)
        result["best_lag_ms"] = round(best[2]*1000)
    return result


def parse(answer):
    """HEADNOD [LONG] [lead seconds] [gain]. Returns (long code, lead, gain)."""
    words = answer.strip().upper().split()
    if not words or words[0] != "HEADNOD":
        raise Stop("Cancelled")
    words = words[1:]
    long = bool(words) and words[0] == "LONG"
    if long:
        words = words[1:]
    lead, gain = LEAD, GAIN
    if len(words) > 2:
        raise Stop("Type HEADNOD, then up to two numbers: prediction seconds and gain")
    try:
        values = [float(w) for w in words]
    except ValueError:
        raise Stop("Cancelled") from None
    if values:
        lead = values[0]
        if not 0 <= lead <= LEAD_MAX:
            raise Stop("Head prediction must be 0 to 0.3 seconds")
    if len(values) > 1:
        gain = values[1]
        if not GAIN_RANGE[0] <= gain <= GAIN_RANGE[1]:
            raise Stop("Gain must be 0.3 to 1.2")
    return long, lead, gain


def flush(head, handset):
    """Packets the headset object queued (BecomeBeni's welcome), sent to their own address."""
    box = getattr(handset, "outbox", None)
    while box:
        packet, peer = box.pop(0)
        try:
            head.sendto(packet, peer)
        except OSError:
            pass


DRAIN_MAX = 64            # robot packets read in one loop iteration at most


class LoopStats:
    """How the Mac's loop kept up: robot packets read per iteration, how long each waited in the
    socket, and the slowest iterations (to find any stall behind a late packet)."""

    WAIT_EDGES = (.005, .02, .05, .075, .15, .3, 1.)

    def __init__(self, clock):
        self.clock = clock
        self.reads = {}               # packets read in an iteration: iterations
        self.waits = [0]*(len(self.WAIT_EDGES)+1)
        self.longest_wait = 0.
        self.slow = []                # (Mac time, iteration seconds, packets read), worst 20
        self.started = None
        self.iterations = 0

    def packet(self, waited):
        i = next((n for n, e in enumerate(self.WAIT_EDGES) if waited <= e), len(self.WAIT_EDGES))
        self.waits[i] += 1
        self.longest_wait = max(self.longest_wait, waited)

    def iteration(self, reads):
        now = self.clock()
        if self.started is not None:
            took = now - self.started
            if took > .04:
                self.slow.append((round(now, 3), round(took, 4), reads))
                self.slow = sorted(self.slow, key=lambda x: -x[1])[:20]
        self.started = now
        self.iterations += 1
        self.reads[reads] = self.reads.get(reads, 0) + 1

    def report(self):
        names = [f"<={int(e*1000)}ms" for e in self.WAIT_EDGES] + [f">{int(self.WAIT_EDGES[-1]*1000)}ms"]
        return dict(iterations=self.iterations,
                    robot_reads_per_iteration={str(k): v for k, v in sorted(self.reads.items())},
                    robot_packet_wait=dict(zip(names, self.waits)),
                    longest_wait_ms=round(self.longest_wait*1000, 1),
                    slowest_iterations=self.slow)


def drain(robot, arrival, runner, loop, clock=time.monotonic):
    """Every queued robot packet this iteration (up to DRAIN_MAX), so none waits behind another
    (the live run of 21 December ended a segment on one packet read late). Returns how many."""
    reads = 0
    while reads < DRAIN_MAX:
        try:
            data, arrived, read = arrival.receive(robot)
        except (BlockingIOError, InterruptedError):
            break
        reads += 1
        waited = (read-arrived)/1e9 if arrived is not None else 0.
        loop.packet(waited)
        runner.robot(data, clock(), waited)
    return reads


def hotspot_peer(ip, own):
    addr = ipaddress.IPv4Address(ip)
    return addr in pilot.HOTSPOT_NETWORK and 2 <= addr.packed[-1] <= 254 and ip != own


def session(head, robot, runner, clock=time.monotonic, keys=sys.stdin, accept=hotspot_peer,
            line=None, farewell=True, setup=300., watch_over=None):
    """robot None: PRACTICE (no robot socket). accept(ip, own): a headset address to read.
    line(runner, now): an optional console line, printed when it returns one.
    farewell False (BecomeBeni's supervisor): no closing asks, the headset stays joined.
    watch_over(runner, now): the supervisor's look each loop (away, requests, state)."""
    arrival = ArrivalClock(robot) if robot is not None else None
    loop = LoopStats(clock)
    runner.loop_stats = loop
    own = head.getsockname()[0]
    timeout = clock() + setup
    last = None
    try:
        while runner.trial.phase != "done":
            if runner.trial.phase == "wait" and clock() > timeout:
                raise Stop("Setup timed out")
            ready, _, _ = select.select([x for x in (head, robot, keys) if x is not None], [], [], .003)
            if keys in ready:
                keys.readline()
                if runner.trial.phase in ("wait", "check"):
                    raise Stop("Stopped in Terminal")
                runner.trial.stop(clock(), "Stopped in Terminal")
            if head in ready:
                data, peer = head.recvfrom(1024)
                try:
                    wanted = accept(peer[0], own)
                except ValueError:
                    wanted = False
                if wanted:
                    runner.head(data, peer, clock())
            reads = drain(robot, arrival, runner, loop, clock) if robot is not None and robot in ready else 0
            loop.iteration(reads)
            packet = runner.step(clock())
            if packet is not None:
                head.sendto(packet, runner.handset.peer)
            flush(head, runner.handset)
            if watch_over is not None:
                watch_over(runner, clock())
            if line is not None:
                text = line(runner, clock())
                if text:
                    print(text, flush=True)
            if runner.trial.phase != last:
                last = runner.trial.phase
                if last in PROMPTS:
                    print("  " + PROMPTS[last], flush=True)
                if last == "check":
                    print("  Headset began. Owner session starting.", flush=True)
    finally:
        try:
            runner.close()
        finally:
            if runner.handset.peer and farewell:
                phase = runner.trial.prompt() if runner.trial.phase == "done" else "halt"
                for _ in range(3):
                    try:
                        head.sendto(runner.handset.ask(phase, clock()), runner.handset.peer)
                    except OSError:
                        pass


def run(folder, view=None, answer=None):
    """view (standing_view.View) adds the camera picture; the follow itself is unchanged.
    answer: the line already typed in the Beni console (None: ask)."""
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   " + (view.title if view else "Headset nod") + "   •   Supervised test")
    print()
    intro = getattr(view, "intro", None)
    for line in (intro() if intro else []):
        print(line)
    if not intro:
        _nod_intro(view)
    try:
        pair = load_key()
    except FileNotFoundError:
        pair = None
    except (ValueError, OSError):
        print("The Mac pairing file could not be verified. Using the 15-digit code.")
        pair = None
    if getattr(view, "supervised", False) and pair is not None:
        from .fpv_supervisor import run_supervised
        return run_supervised(folder, view, pair, answer)
    _run(folder, view, pair, answer)


def _nod_intro(view):
    print("Look up or down in Beni Nod and a standing Beni tilts to follow, for 2 minutes.")
    print("Move your head any way you like; Beni follows up and down as far as it can.")
    print("Level head asks for a level Beni. Head movements under 1° are ignored.")
    print("If head tracking drops out, Beni returns to level and waits for it.")
    print("Beni on a clear, level, hard floor, two metres free on every side, tape by each wheel.")
    print("In Pilot: Camera Manual, separate steering, low gear, default height. Stand Beni up,")
    print("then close Pilot fully. Keep the phone in your hand.")
    print("Join the Mac and Vision Pro to Beni Wi-Fi. Open Beni Nod. No camera request.")
    if view:
        view.banner()
    print("The Mac never asks Beni to stand, fold, drive, turn, jump or change height.")
    print("Return here or Stop in the headset ends: Beni is brought back to level, then let go.")
    print("A lost radio link can prevent that request arriving. Fold Beni in Pilot afterwards.")


def _run(folder, view, pair, answer=None):
    if view:
        long, lead, gain = view.parse(answer if answer is not None else input(view.question))
    else:
        answer = answer if answer is not None else input("\nType HEADNOD when Beni is standing with Pilot closed, or Return to cancel"
                       " (HEADNOD 0.1 0.8 sets prediction seconds and gain) > ")
        long, lead, gain = parse(answer)
    print(f"Head prediction {lead} s, gain {gain}." + (" " + view.settings() if view else ""))
    practice = getattr(view, "practice", False)
    if practice:                      # no robot: the headset may be on any network the Mac is on
        address = None
        source = pilot.route_source(pilot.BENI_HOTSPOT, 9007)
    else:
        address = pilot.beni_address()
        source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    words(runtime[1], FOLLOW_STEPS)
    if getattr(view, "audit", None):
        view.audit(runtime[1])        # Headset Look: its whole allowlist, before anything is sent
    identity = None if practice else paired.load_pair(pilot.PROFILE)
    host = f"{int(source.split('.')[-1]):03}"
    if pair and not long:
        digits = host + f"{secrets.randbelow(1000):03}"
        key = short_key(pair, digits)
        display = "6-digit code in Beni Nod    " + digits
    else:
        pin = f"{secrets.randbelow(10**12):012d}"
        key = pin.encode()
        display = f"15-digit code in Beni Nod    {host} {pin[:4]} {pin[4:8]} {pin[8:]}"
    handset = view.make_headset(key) if getattr(view, "make_headset", None) else Headset(key, nod=True)
    watch = Watch()
    trial = (view.make_trial(lead, gain) if getattr(view, "make_trial", None)
             else Follow(lead=lead, gain=gain))
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope=view.scope if view else "headset standing nod", complete=False,
                  pitch_counts=FOLLOW_STEPS,
                  mapping=dict(engage_deg=ENGAGE/10, release_deg=RELEASE/10, neutral=NEUTRAL,
                               gain=gain, deg_per_count=DEG_PER_COUNT,
                               counts="clamp(NEUTRAL + round(GAIN * sign(q) * max(0, |q| - ENGAGE)"
                                      " / DEG_PER_COUNT), -31, 31), q = p + clamp(LEAD * rate, 6)",
                               lead_s=lead, follow_counts_per_heartbeat=FOLLOW_STEP,
                               ramp_s_per_count=RAMP, dither_s=DITHER, ask_s=FAST_ASK))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as head, \
            contextlib.ExitStack() as stack:
        head.bind(("0.0.0.0" if practice else source, PORT))
        head.setblocking(False)
        robot = None
        if not practice:
            robot = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
        if view:
            send = robot.send if robot is not None else (lambda data: None)
            runner = view.runner(handset, trial, watch, head,
                                 lambda: view.link(send, identity, watch, runtime))
        else:
            runner = Runner(handset, trial, watch,
                            lambda: StandingLink(robot.send, identity, watch, *runtime,
                                                 steps=FOLLOW_STEPS))
        if practice:
            print(f"\nPRACTICE: the Mac is {source} on this network. Nothing is sent to any robot.")
        print(f"\nEnter this {display}\n")
        print("In Beni Nod choose Connect to Mac, face forward with your head level, then Begin.")
        try:
            if practice:
                from .fpv_practice import private
                session(head, None, runner, accept=lambda ip, own: private(ip) and ip != own,
                        line=view.line)
            else:
                # Beni on a shared network: the headset is on it too, not on 192.168.7.x
                peers = hotspot_peer if address == pilot.BENI_HOTSPOT else (
                    lambda ip, own: ipaddress.ip_address(ip).is_private and ip != own)
                session(head, robot, runner, accept=peers, line=getattr(view, "line", None))
            report["result"] = trial.reason or "sequence complete"
        except (KeyboardInterrupt, Exception) as exc:
            report["result"] = str(exc) if isinstance(exc, (Stop, HeadsetStop)) else type(exc).__name__
            raise
        finally:
            link = runner.link
            report["sent"] = {str(k): v for k, v in sorted(link.sent.items())} if link else {}
            report["authenticated"] = bool(link and link.authenticated)
            report["complete"] = bool(trial.complete and not trial.reason
                                      and report.get("result") == "sequence complete")
            report["events_ms"] = trial.events
            rtt = runner.rtt
            report["rtt_ms"] = (dict(count=len(rtt), median=statistics.median(rtt), max=max(rtt))
                                if rtt else None)
            report.update(analyse(watch, trial))
            if view:
                try:
                    report.update(view.report(runner, watch, trial))
                except Exception as exc:          # the follow report is still written
                    report["view_report_error"] = type(exc).__name__
            prefix = getattr(view, "prefix", "Beni-headview-") if view else "Beni-headnod-"
            path = folder / time.strftime((prefix)
                                          + "%Y%m%d-%H%M%S.json")
            with open(path, "x", opener=lambda n, flags: os.open(n, flags, 0o600)) as out:
                json.dump(report, out, allow_nan=False)
            print()
            print("Result:", report.get("result"))
            if report.get("hint"):
                print(report["hint"])
            print("Requested heartbeats by pitch count", report["sent"])
            if report.get("level_pitch_deg") is not None:
                print(f"Level pitch while the Mac held it {report['level_pitch_deg']:+.1f}°")
            for k, value in report["follow_pitch_by_request"].items():
                print(f"  request {k:>3}: median reported pitch {value['median_pitch_deg']:+.1f}°"
                      f"  ({value['readings']} readings)")
            if report["head_tenths"]:
                print(f"Head pitch ranged {report['head_tenths']['min']/10:+.1f}° to "
                      f"{report['head_tenths']['max']/10:+.1f}°")
            print(f"Dither toggles {report['dither_toggles']}. Autonomous interaction share during"
                  f" follow {report['follow_ego_active_share']}.")
            track = report["tracking"]
            print(f"Tracking at best lag {track['best_lag_ms']} ms: correlation"
                  f" {track['best_correlation']}, slope {track['best_slope']}."
                  f" At zero lag: {track['correlation']}, {track['slope']}.")
            print(f"Heartbeats {report['heartbeat_interval']}. Reach {report['reach_deg']}.")
            lag = report["lag_ms"]
            print(f"Lag: head->request {lag['head_to_request']} ms, request->pitch"
                  f" {lag['request_to_pitch']} ms, head->pitch {lag['head_to_pitch']} ms"
                  f" (head prediction {report['lead_s']} s)")
            print(f"Overshoot {report['overshoot_deg']} deg. Pitch rate max"
                  f" {report['follow_pitch_rate_max_deg_s']} deg/s. Late-pose holds"
                  f" {report['pose_gap_holds']}, longest pose gap {report['longest_pose_gap_ms']} ms.")
            print(f"Level-and-wait for missing head poses {report['neutral_waits']} times,"
                  f" {report['neutral_wait_s']} s in all. Headset hold answers"
                  f" {report['headset_hold_answers']}.")
            for name, value in report["travel"].items():
                print(f"  {name} distance counter net {value['net_mm']:+.0f} mm")
            ego = report["autonomous_interaction"]
            print(f"Autonomous interaction flag {ego['at_start']} at the start, {ego['at_end']} at the end.")
            if view:
                view.summary(report)
            print(f"Saved {path.name}. Check by sight what Beni actually did.")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(Path(sys.argv[1]))
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (Stop, HeadsetStop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)
    finally:
        print("Fold Beni in Pilot, then rejoin normal Wi-Fi.")
