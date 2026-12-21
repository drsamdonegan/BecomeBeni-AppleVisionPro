"""PRACTICE: the whole FPV run against a stand-in Beni. No robot socket is ever opened.

Reconnects must be robust. PRACTICE is where that is proven before Beni: the real FPV trial, the real allowlist audit, the real headset link and
the real picture path (a recorded Beni session decoded and sent at its own pace, in a loop), with
the robot replaced by a stand-in that reports standing status at Beni's rates and answers the
heartbeat words it is sent (turn, head pan, drive) with plausible motion.

Every word the stand-in receives is looked up in the audited allowlist first, exactly as the real
link does, then unpacked: so a word FPV could not send to Beni cannot reach the stand-in either.
It runs on any network; the headset may join from any private address (the key still decides).
"""
from __future__ import annotations

import bisect
import ipaddress
import math
import time
from pathlib import Path

from . import standing_fpv as fpv
from . import standing_headdrive as hd
from . import video_measure as vm
from .feedback import Feedback
from .standing_nod import MODE, POWER, ROBOT, STANDING

ROBOT_EVERY, MODE_EVERY, POWER_EVERY = .1, .2, 1.     # ROBOT measured 10/s on 20 December
FORWARD_START, BACK_START = 200, 40      # counts where the stand-in starts to roll (FORWARD, 23:52)
CM_S_PER_COUNT = .12                     # beyond the start; +400 gave about +27 cm/s
TURN_DEG_S_PER_COUNT = .1                # without TURN 1's curve
PAN_T63 = .25                            # s for the head pan to reach 63 % of a new angle
PRINT_EVERY = 1.                         # s between the console lines
PRACTICE_CAPS = dict(ch0_max=1000, ch0_dead=40, forward_sign=1, ch1_max=400, ch1_dead=25,
                     cm_s_per_count=CM_S_PER_COUNT, turn_ok=True,
                     why="PRACTICE: stand-in numbers (no DRIVE calibration needed).")


def plain(ip):
    """An IPv4 address seen through the Mac's IPv6 socket (::ffff:a.b.c.d) as plain IPv4."""
    try:
        addr = ipaddress.ip_address(ip)
    except ValueError:
        return ip
    mapped = getattr(addr, "ipv4_mapped", None)
    return str(mapped) if mapped is not None else ip


def private(ip):
    """A headset address PRACTICE accepts: private or link-local, never loopback or public."""
    try:
        addr = ipaddress.ip_address(plain(ip))
    except ValueError:
        return False
    return (addr.is_private or addr.is_link_local) and not addr.is_loopback and not addr.is_unspecified


def _interp(curve, x):
    xs = [c for c, _ in curve]
    if x <= xs[0]:
        return curve[0][1]*x/xs[0] if xs[0] else 0.
    i = bisect.bisect_left(xs, x)
    if i >= len(curve):
        return curve[-1][1]
    (x0, y0), (x1, y1) = curve[i-1], curve[i]
    return y0 + (y1-y0)*(x-x0)/max(1e-9, x1-x0)


SPORT_FACTOR = 2.


class StandIn:
    """A standing Beni that answers heartbeat words: body heading (degrees, the picture's sign),
    head pan angle, speed (cm/s, forward positive) and the distance counters."""

    def __init__(self, caps, table=None):
        self.caps, self.table = caps, table
        self.heading = 0.
        self.pan = 0.
        self.speed = 0.
        self.trip = 1.0
        self.session = .5
        self.word = None              # the last unpacked heartbeat
        self.at = None
        self.words = 0
        self.standing = True
        self.pitch = -2               # tenths; a TILT drill swings it past the limit
        self.pitch_until = None
        self.roll = -5
        self.stunt = None             # (name, began): a jump or flip swings pitch or roll
        self.stunts = []

    def hear(self, hb):
        self.word = hb
        self.words += 1
        if (hb.jump_cmd or hb.flip_cmd) and self.stunt is None and self.at is not None:
            name = "jump" if hb.jump_cmd else ("forward", "back", "left", "right")[hb.flip_cmd - 1]
            self.stunt = (name, self.at)
            self.stunts.append(name)

    def turn_rate(self, off):
        c = self.caps
        size = abs(off)
        if size <= c.ch1_dead:
            return 0.
        rate = (_interp(c.curve, size) if c.curve else (size - c.ch1_dead)*TURN_DEG_S_PER_COUNT)
        return math.copysign(min(75., rate), off)*c.turn_sign

    def roll_speed(self, off):
        forward = off*self.caps.forward_sign
        start = FORWARD_START if forward > 0 else BACK_START
        if abs(forward) <= start:
            return 0.
        return math.copysign((abs(forward) - start)*CM_S_PER_COUNT, forward)

    def step(self, now):
        dt = 0. if self.at is None else max(0., min(.1, now - self.at))
        self.at = now
        if self.pitch_until is not None and now >= self.pitch_until:
            self.pitch, self.pitch_until = -2, None
        if self.stunt is not None:
            # the move itself (well past the 25 and 8 degree stops), then 1 s of wobble, then level
            name, began = self.stunt
            age = now - began
            big = 900 if age < 1.2 else 120 if age < 2.4 else 0
            sign = -1 if name in ("back", "left") else 1
            if name in ("left", "right"):
                self.roll = -5 + sign*big
            else:
                self.pitch = -2 + sign*(big if name != "jump" else big//3)
            if age >= 2.4:
                self.stunt, self.pitch, self.roll = None, -2, -5
        hb = self.word
        if hb is None or not self.standing:
            self.speed = 0.
            return
        rate = self.turn_rate(hb.ch1 - 1000)
        self.heading += rate*dt
        want = self.table.angle(hb.ch2 - 1000) if self.table is not None else 0.
        self.pan += (want - self.pan)*(1 - math.exp(-dt/PAN_T63))
        target = self.roll_speed(hb.ch0 - 1000)
        if hb.nav_flag == 2:
            target *= SPORT_FACTOR            # the stand-in's Sport: twice Standard's speed
        self.speed += (target - self.speed)*(1 - math.exp(-dt/.3))
        self.trip += abs(self.speed)/100*dt
        self.session += abs(self.speed)/100*dt

    def camera(self):
        return self.heading + self.pan


class Status:
    """The three status topics FPV's Watch needs, encoded as Beni sends them."""

    def __init__(self):
        self.types = Feedback().types

    def encode(self, topic, fields):
        msg = self.types[topic]()
        for key, val in fields.items():
            setattr(msg.data, key, val)
        return msg.SerializeToString()

    def robot(self, standin):
        return self.encode(ROBOT, dict(
            robot_state=STANDING if standin.standing else 1, velocity=round(standin.speed),
            pitch_angle=standin.pitch, roll_angle=standin.roll,
            gimbal_angle=int(round(((standin.heading*10 + 1800) % 3600) - 1800)),
            abnormal_flags=0, height=16, trip_odom_dis=standin.trip,
            session_odom_dis=standin.session))

    def mode(self):
        return self.encode(MODE, dict(current_mode=1, sub_mode=0, is_locked=0, is_paused=0,
                                      ego_active=0, sub_mode_state=bytes(14)))

    def power(self):
        return self.encode(POWER, dict(soc=80, power_bits=1, abnormal_flags=0))


class Recording:
    """A recorded Beni session (.hevcraw) played at its own pace, in a loop."""

    def __init__(self, path, clock=time.monotonic):
        self.path = Path(path) if path else None
        self.units = list(vm.read_raw(self.path)) if self.path else []
        self.start = None
        self.index = 0
        self.loops = 0
        self.span = (self.units[-1][0] - self.units[0][0] + .033) if self.units else 0.

    def due(self, now):
        """Every access unit whose time has come, in order."""
        if not self.units:
            return []
        if self.start is None:
            self.start = now
        out = []
        first = self.units[0][0]
        while True:
            arrived, unit = self.units[self.index]
            at = self.start + self.loops*self.span + (arrived - first)
            if at > now:
                return out
            out.append(unit)
            self.index += 1
            if self.index == len(self.units):
                self.index, self.loops = 0, self.loops + 1


def newest_recording(*folders):
    found = [p for f in folders if f and Path(f).is_dir() for p in Path(f).glob("*.hevcraw")
             if p.stat().st_size > 100_000]
    return max(found, key=lambda p: p.stat().st_mtime) if found else None


class PracticeLink:
    """LookLink's shape with the stand-in in place of Beni's owner session."""

    def __init__(self, watch, media, video, frames, offset, standin, recording, clock=time.monotonic):
        from collections import Counter
        self.watch, self.media, self.video, self.frames = watch, media, video, frames
        self.offset, self.standin, self.recording = offset, standin, recording
        self.status = Status()
        self.authenticated = True
        self.ready = True
        self.sent = Counter()
        self.turn_sent = Counter()
        self.log, self.turn_log = [], []
        self.word_log = []            # (Mac time, word hex) at each change, as on the real link
        self.next_frame = 0.
        self.due = dict(robot=0., mode=0., power=0.)
        self.closing = False
        self.beni_lost_until = None   # a drill: the stand-in goes quiet until then
        self.unknown_words = 0

    def receive(self, data, stamp):
        return None

    def lose_beni(self, now, seconds):
        self.beni_lost_until = now + seconds

    def _status(self, now):
        if self.beni_lost_until is not None and now < self.beni_lost_until:
            return
        s, w = self.status, self.watch
        if now >= self.due["robot"]:
            self.due["robot"] = now + ROBOT_EVERY
            w.observe(ROBOT, s.robot(self.standin), now)
        if now >= self.due["mode"]:
            self.due["mode"] = now + MODE_EVERY
            w.observe(MODE, s.mode(), now)
        if now >= self.due["power"]:
            self.due["power"] = now + POWER_EVERY
            w.observe(POWER, s.power(), now)

    def _pictures(self, now):
        if self.beni_lost_until is not None and now < self.beni_lost_until:
            return
        for unit in self.recording.due(now):
            self.video.segment(unit, 0, now)

    def _send(self, k, now):
        off = 0 if self.closing else self.offset()
        frame = self.frames.get((k, off))
        if frame is None:
            self.unknown_words += 1
            raise fpv.Stop("Unexpected control state")
        word = bytes(frame).hex()
        if (not self.word_log or self.word_log[-1][1] != word) and len(self.word_log) < 200000:
            self.word_log.append((now, word))
        self.standin.hear(self.media.RcHeartbeat.unpack(frame))
        self.sent[k] += 1
        self.turn_sent[off] += 1
        self.turn_log.append((now, off))
        self.log.append((now, k))

    def update(self, trial, now):
        self.trial = trial
        drill = getattr(self, "drill", None)
        if drill is not None:
            drill(self, now)
        self.standin.step(now)
        self._status(now)
        self._pictures(now)
        trial.tick(now, self.watch)
        k = trial.request(now)
        self.watch.label = (trial.phase, k or 0)
        if k is not None and now >= self.next_frame:
            self._send(k, now)
            late = now - self.next_frame
            self.next_frame = now + .02 if late >= .02 else self.next_frame + .02

    def close(self):
        self.closing = True


class PracticeView(fpv.FpvView):
    """FpvView with the stand-in as its link."""
    title = "FPV PRACTICE"
    scope = "practice: stand-in Beni, no robot"
    prefix = "Beni-practice-"
    practice = True

    def __init__(self, folder, recording=None, clock=time.monotonic):
        super().__init__(folder)
        if self.caps.ch0_max == 0 or not self.caps.ch1_max:
            self.caps = hd.Caps(**PRACTICE_CAPS)
        self.recording_path = recording or newest_recording(folder)
        self.standin = None
        self.link_ = None
        self.printed = 0.
        self.clock = clock
        self.drills = []              # [seconds after the first link, seconds lost, fired]
        self.faults = []              # [seconds after the first link, kind, fired]: TILT, LATE
        self.began = None
        self.down_until = None        # the stand-in Beni refuses owner sessions until then
        self.refused = []             # Mac times a practice owner session was refused

    def lost_drill(self, link, now):
        """LOSE=s@t: t seconds into the run the stand-in goes quiet for s seconds (status and
        pictures stop, and new owner sessions are refused until it is back)."""
        for d in self.drills:
            if not d[2] and now - self.began >= d[0]:
                d[2] = True
                link.lose_beni(now, d[1])
                self.down_until = now + d[1]
                print(f"  PRACTICE drill: stand-in Beni lost for {d[1]:g} s", flush=True)
        for f in self.faults:
            if f[2] or now - self.began < f[0]:
                continue
            f[2] = True
            if f[1] == "TILT":          # a wobble past the pitch limit while standing
                link.standin.pitch, link.standin.pitch_until = 300, now + .4
                print("  PRACTICE drill: stand-in Beni tips 30 degrees", flush=True)
            elif f[1] == "LATE":        # a robot packet read late (as the live run of 21 December)
                late = getattr(getattr(link, "trial", None), "late_packet", None)
                if late is not None:
                    late(now, .2)
                print("  PRACTICE drill: a robot packet read 200 ms late", flush=True)

    def intro(self):
        found = (f"Pictures: {self.recording_path.name}, looped." if self.recording_path else
                 "No recording found: no pictures, so the wheels stay at zero (picture frozen).")
        return ["PRACTICE: the whole FPV run with a stand-in Beni. Nothing is sent to any robot.",
                found, "Open BecomeBeni on any Wi-Fi the Mac is on and connect as usual.",
                "Return here or Stop in the headset ends."]

    def parse(self, answer):
        words = (answer or "FPV").split()
        rest = []
        for w in words[1:]:
            if w.upper() == "PRACTICE":
                continue
            if w.upper().startswith(("TILT=", "LATE=")):
                try:
                    self.faults += [[float(at), w[:4].upper(), False] for at in w[5:].split(",")]
                except ValueError:
                    raise fpv.Stop(f"{w[:4].upper()}= takes start seconds, e.g. {w[:4].upper()}=20,40") from None
                continue
            if w.upper().startswith("LOSE="):
                try:
                    for item in w[5:].split(","):
                        lost, _, at = item.partition("@")
                        self.drills.append([float(at), float(lost), False])
                except ValueError:
                    raise fpv.Stop("LOSE= takes seconds@start, e.g. LOSE=5@20,60@90") from None
                continue
            rest.append(w)
        return super().parse(" ".join(["FPV", *rest]))

    def link(self, send, identity, watch, runtime):
        now = self.clock()
        if self.down_until is not None and now < self.down_until:
            self.refused.append(now)
            raise fpv.Stop("Owner authentication timed out (PRACTICE: the stand-in Beni is away)")
        frames = self.frames or self._words(runtime[1])
        trial = self.trial
        if self.standin is None:           # one stand-in for the whole run, across reconnects
            self.standin = StandIn(self.caps, self.table)
        if self.began is None:
            self.began = now
        self.link_ = PracticeLink(watch, runtime[1], self.video, frames, trial.frame_offset,
                                  self.standin, Recording(self.recording_path))
        self.link_.drill = self.lost_drill
        return self.link_

    def runner(self, handset, trial, watch, sock, make_link):
        made = super().runner(handset, trial, watch, sock, make_link)
        view_ = self
        last = {}

        def shift(t, record):
            # The recording's own motion says nothing about the stand-in: measure the stand-in.
            s = view_.standin
            if s is None:
                return trial.yaw.add(t, None)
            cam = s.camera()
            prev = last.get("cam", cam)
            last["cam"] = cam
            dx = max(-vm.WIDTH/4 + 1, min(vm.WIDTH/4 - 1, -(cam - prev)*trial.yaw.k))
            return trial.yaw.add(t, (dx, 0., 0., 1.))
        from . import standing_view as view
        log = self.folder / f"{self.prefix}{self.stamp}-decoder.log"
        rate = self.opts["rate"]
        self.video = view.Video(lambda: vm.LiveDecoder(log, jpeg=True, on_shift=shift, jpeg_rate=rate))
        made.video = self.video
        return made

    def line(self, runner, now):
        """One console line a second: what the headset says and what would go to Beni."""
        if now - self.printed < PRINT_EVERY or self.trial is None or self.trial.phase == "wait":
            return None
        self.printed = now
        t, h = self.trial, runner.handset
        diag = getattr(h, "diag", None)
        hands = diag.summary() if diag is not None else "hands: no report yet"
        ch0, ch1 = t.wheels
        s = self.standin
        body = f"stand-in {s.speed:+.0f} cm/s heading {s.heading:+.0f}°" if s else "stand-in idle"
        voice = getattr(self, "voice_line", None)
        return (f"  {t.phase:7} ch0 {ch0:+5d} ch1 {ch1:+5d}  {body}  {hands}"
                + (f"  {voice()}" if voice else ""))

    def report(self, runner, watch, trial):
        out = super().report(runner, watch, trial)
        link = self.link_
        out["practice"] = dict(recording=self.recording_path.name if self.recording_path else None,
                               loops=link.recording.loops if link else 0,
                               words=self.standin.words if self.standin else 0,
                               unknown_words=link.unknown_words if link else 0)
        return out


def run(folder, answer="FPV PRACTICE"):
    from . import standing_follow as follow
    fpv.options(" ".join(w for w in answer.split() if w.upper() != "PRACTICE"
                         and not w.upper().startswith(("LOSE=", "TILT=", "LATE="))))
    print("FPV PRACTICE   •   Stand-in Beni, nothing sent to a robot")
    return follow.run(folder, PracticeView(folder), answer)
