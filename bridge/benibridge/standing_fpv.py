"""FPV: one run for looking and driving, from Beni Nod (version 7: two-hand tank; 6: one pad).

The same experience as Apple's own: the system hand and pinch tracking, in one app.

HEADLOOK's COMBO loop (head pitch tilts Beni, head yaw uses the head pan and the wheels), plus
driving. Beni Nod 7: pinch with BOTH hands anywhere (no pad to look at) and push each hand away
from you or pull it back, as tank tracks: both forward = forward, one forward and one back =
turn on the spot. It answers each hand's push in millimetres ("l<p>:<y>:t<left>:<right>"); the Mac
maps it: dead zone DEAD_MM, full at TRAVEL_MM (TRAVEL= at the prompt, default 30 cm), a cubic
curve (CURVE=; half the travel gives an eighth), the whole ch0 range and the whole turn range.
Beni Nod 6's one-hand pad answers (":<throttle>:<turn>" thousandths) still work, on the same curve.

No speed limits beyond Beni's own, and no obstacle blocks. So FPV has no leash, path cap, speed stop, travelling-speed rule, 0.30 m marks
stop or wheel-speed stop.

Speed gear (nebi 0.2.0, 21 December 2026): bits 56-57 of the drive word are the speed gear (Soft 0,
Standard 1, Sport 2), not an obstacle flag; bits 54-55 are a posture trigger and are never sent.
FPV drives in Standard unless GEAR= says otherwise or the headset asks for another gear while the
wheels are at zero. Sport stays locked until CALIBRATE has run in Sport. Forward and backward have
their own start counts (FORWARD, 23:52: forward starts near 200, backward near 40).

What stays: not standing, a fault, pitch or roll, battery, stale status, the headset gone (60 s),
Stop/Return. Wheels zero in the next heartbeat on: a released pinch ("drive0" also comes at once),
a drive answer older than COMMAND_AGE, the picture frozen more than FROZEN_S. Speed rises over
RISE_S at most and falls at once. A doubt in the picture-measured turn (still turning after
centring, moved instead of turning) never ends the run: head look stops turning the body for
LOOK_PAUSE, the headset shows a note, video and driving go on, and the pause is logged.
Beni folded? The run first stands it up with the audited STAND sequence.
"""
from __future__ import annotations

import hmac
import json
import math
import re
import secrets
import time

from . import standing_headdrive as hd, standing_look as look
from .fpv_actions import Actions, ActionPose, COMMANDS, STUNTS, NEUTRAL
from .fpv_horn import request_horn
from .fpv_record_panel import RecordPanel
from .pan_trial import Headset, Stop
from .standing_combo import Stop as WordStop
from .standing_combo import ComboWords
from .standing_follow import FOLLOW_STEP, PERIOD
from .standing_look import CENTRE, SHIFTS
from .feedback import ROBOT as ROBOT_TOPIC

FPV_HEADSET = dict(wait="fpvWait", check="fpvCheck", center="fpvCenter", follow="fpvFollow",
                   end="fpvEnd")
LOOK_ANSWER = re.compile(r"(-?[0-9]{1,3}):(-?[0-9]{1,3})(?::(t?)(-?[0-9]{1,4}):(-?[0-9]{1,4}))?")
HAND_MM_MAX = 999              # a hand push beyond this (mm) is not a pinch the app can make
DEAD_MM = 8                    # Codex's tank dead zone
TRAVEL_MM = 250                # push for full speed (TRAVEL= in cm at the prompt)
CURVE = 2.                     # applied to throttle and turn after mixing: half travel, a quarter
STRAIGHT = .10                 # a turn under 10% of the throttle (in mm) is a straight push
CH0_FULL = 1000                # the whole drive channel
TURN_FULL = 1000               # the whole turn channel, for the hands only
RISE_S = .3                    # zero to full takes at least this long; decreases are immediate
COMMAND_AGE = .25              # s: an older drive answer drives nothing
FROZEN_S = .5                  # s without a new picture from Beni: wheels zero
LOOK_PAUSE = 1.5               # s head look leaves the body alone after a turn-measurement doubt
SILENT_S = 60.                 # s without the headset before the run ends (rejoin within this)
JPEG_RATE = 60                 # pictures a second to the headset (RATE=30 to go back)
FLAG_LOOK_PAUSED = 4                                         # picture tag flags
GEAR_SHIFT = 3                 # tag flags bits 3-4: the gear in use (0 Soft, 1 Standard, 2 Sport)
GEARS = {"SOFT": 0, "STANDARD": 1, "SPORT": 2}
GEAR_DEFAULT = 1
FORWARD_START, BACK_START = 200, 40      # counts where Beni starts to roll each way (FORWARD, 23:52)
SPEEDS = ("normal", "fast")    # top speed: today's Standard, or Sport for forward pushes (fpv_speed)
SPEED_DEFAULT = "fast"
STEADY_DEG, STEADY_S = 4., 1.  # after a tilt or lean fault: level within this for this long first
TILT_FAULTS = ("Pitch", "Roll", "Lean", "lean", "tilt")
GEAR_ZERO_S = .06              # zero wheels this long after a gear change (at least two heartbeats)


HDIAG = re.compile(r"([LR])([01]):(-?[0-9]{1,4}):([01]):([01]):([01])")
HDROP = ("contact", "system", "both", "tracking", "idle", "none")


class HandDiag:
    """BecomeBeni's hand report, twice a second ("hdiag"), and each drive release ("hdrop")."""

    def __init__(self):
        self.latest = None            # (Mac time, {L: (...), R: (...)}, events, pose nil, both s, drops, engagements)
        self.reports = 0
        self.drops = []               # (Mac time, hand, source, gap mm, tracking age ms)
        self.log = []                 # (Mac time, the line) of every report, for the run report

    def read(self, parts, now):
        """parts after "pan1 <sid>". True when it was a hand report."""
        if parts[0] == "hdrop" and len(parts) == 5 and parts[1] in ("L", "R") and parts[2] in HDROP:
            try:
                self.drops.append((now, parts[1], parts[2], int(parts[3]), int(parts[4])))
            except ValueError:
                return True
            del self.drops[:-500]
            return True
        if parts[0] != "hdiag" or len(parts) != 8:
            return False
        hands = {}
        for text in parts[1:3]:
            m = HDIAG.fullmatch(text)
            if not m:
                return True
            hands[m[1]] = dict(tracked=m[2] == "1", gap_mm=int(m[3]), contact=m[4] == "1",
                               system=m[5] == "1", held=m[6] == "1")
        try:
            events = [[int(x) for x in group.split(":")] for group in parts[3][1:].split(",")]
            pose_nil, both, drops, engaged = (int(p[1:]) for p in parts[4:8])
        except ValueError:
            return True
        self.latest = (now, hands, events, pose_nil, both/10, drops, engaged)
        self.reports += 1
        if len(self.log) < 20000:
            self.log.append((now, " ".join(parts)))
        return True

    def summary(self):
        if self.latest is None:
            return "hands: no report yet"
        _, hands, events, pose_nil, both, drops, engaged = self.latest

        def one(k):
            h = hands.get(k)
            if not h:
                return f"{k} ?"
            seen = f"{h['gap_mm']}mm" if h["tracked"] else "untracked"
            return (f"{k} {seen} {'C' if h['contact'] else '-'}{'S' if h['system'] else '-'}"
                    f"{'H' if h['held'] else '-'}")
        names = ("L", "R", "?")
        ev = " ".join(f"{n}{e[0]}/{e[1]}/{e[2]}" for n, e in zip(names, events) if len(e) == 3)
        return (f"hands: {one('L')}  {one('R')}  pinches {ev}  pose-nil {pose_nil}  both {both:.1f}s"
                f"  drives {engaged}  drops {drops}")

    def report(self, origin):
        return dict(reports=self.reports, latest=None if self.latest is None else dict(
            hands=self.latest[1], events=self.latest[2], pose_nil=self.latest[3],
            both_held_s=self.latest[4], drops=self.latest[5], engagements=self.latest[6]),
            drops_ms=[[round((t-origin)*1000), *rest] for t, *rest in self.drops],
            lines_ms=[[round((t-origin)*1000), line] for t, line in self.log[::2]])


NONCE = re.compile(r"[0-9a-f]{32}")
SID = re.compile(r"[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}")
REQUESTS = ("stand", "sit", "pause", "resume")


def session_key(base, app_nonce, mac_nonce):
    """BecomeBeni: no code to type. Both sides hold the base key provisioned at install; each
    hello makes a fresh session key from the app's nonce and the Mac's."""
    return hmac.digest(base, f"BeniFPV-session-v1/{app_nonce}/{mac_nonce}".encode(), "sha256")


class FpvHeadset(Headset):
    """Beni Nod's look answers, with ":t<left mm>:<right mm>" while both hands pinch (Beni Nod 7)
    or ":<throttle>:<turn>" thousandths (Beni Nod 6's pad), and the immediate "drive0" on release.

    With base (BecomeBeni): "pan2 hello <sid> <app nonce>" signed with the provisioned base key
    starts or rejoins a session from any address; the Mac answers "pan2 welcome <sid> <app nonce>
    <Mac nonce>" and both sign everything after with session_key. A nonce is never accepted twice,
    and each rejoin makes the earlier session's packets worthless."""

    def __init__(self, key, base=None):
        super().__init__(key, look=True)
        self.base = base
        self.generation = 0
        self.record_panel = RecordPanel()
        self.horn_until = self.motion_until = 0.
        self.releases = 0             # "drive0": the pinch ended
        self.driving = 0              # answers that carried the pad
        self.diag = HandDiag()
        self.outbox = []              # (packet, address) the session loop sends
        self.last_heard = None        # Mac time of the newest verified packet
        self.requests = []            # (Mac time, word): stand, sit, pause, resume
        self.nonces = set()
        self.rejoins = []             # (Mac time, address) of each accepted hello
        self.paused = False
        self.voice_in = []            # (sealed talk frame, address): fpv_voice opens them
        self.voice_wants = []         # (listen, mic, talk number) from "voice ..." packets
        self.voice_notes = []         # (Mac time, text) from "vnote ..." packets
        self.began = False            # the latest hello said the app had begun this run
        self.noise_wants = []         # "noise off|low|high" from the headset's Beni noise control
        self.settings = {}            # the app's "set travel N" / "set curve N": the latest of each

    def welcome(self, data, peer, now):
        """A BecomeBeni hello: a fresh session from any address, else nothing."""
        if (self.base is None or not 32 < len(data) <= 220
                or not hmac.compare_digest(data, data[:-32] + hmac.digest(self.base, data[:-32], "sha256"))):
            return False
        parts = data[:-32].decode("ascii", "replace").split(" ")
        if (len(parts) not in (4, 5) or parts[:2] != ["pan2", "hello"] or not SID.fullmatch(parts[2])
                or not NONCE.fullmatch(parts[3]) or parts[3] in self.nonces
                or (len(parts) == 5 and parts[4] != "began")):
            return False
        self.began = len(parts) == 5      # the app had begun this run: carry on with no Begin
        self.nonces.add(parts[3])
        self.generation += 1
        self.record_panel.interrupt()
        mine = secrets.token_hex(16)
        self.key = session_key(self.base, parts[3], mine)
        self.sid, self.peer = parts[2], peer
        self.pending, self.accepted, self.index = {}, 0, self.index
        body = f"pan2 welcome {parts[2]} {parts[3]} {mine}".encode()
        self.outbox.append((body + hmac.digest(self.base, body, "sha256"), peer))
        self.rejoins.append((now, peer))
        self.last_heard = now
        self.paused = False
        return True

    def state(self, word, detail=""):
        """'pan1 <sid> state <word> <detail>' for the headset: which link is down, and why."""
        text = " ".join(f"state {word} {detail}".split())[:150]
        return self.sign(f"pan1 {self.sid} {text}".encode())

    def read(self, data, peer, now):
        if data.startswith(b"pan2 "):
            self.welcome(data, peer, now)
            return None
        if data.startswith(b"bva1"):
            if self.peer is not None and peer == self.peer and len(self.voice_in) < 20:
                self.voice_in.append((data, peer))
            return None
        if not 32 < len(data) <= 220 or not hmac.compare_digest(data, self.sign(data[:-32])):
            return None
        parts = data[:-32].decode("ascii", "replace").split(" ")
        if self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]:
            self.last_heard = now
            if len(parts) == 5 and parts[2] == "record":
                if self.generation and not self.paused:
                    self.record_panel.accept(parts[3], parts[4], now)
                return None
            if len(parts) == 3 and parts[2] in REQUESTS:
                if parts[2] in ("pause", "sit"):
                    self.record_panel.interrupt()
                self.requests.append((now, parts[2]))
                if parts[2] in ("pause", "resume"):
                    self.paused = parts[2] == "pause"
                return None
        if self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid] \
                and len(parts) > 3 and parts[2] == "vnote":
            # the app's own voice notes (permission, audio faults, mic turned off and why)
            if len(self.voice_notes) < 600:
                self.voice_notes.append((now, " ".join(parts[3:])[:120]))
            self.last_heard = now
            return None
        if self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid] \
                and len(parts) > 2 and parts[2] == "voice":
            from .fpv_voice import parse_want
            want = parse_want(parts[2:])
            if want is not None:
                self.last_heard = now
                self.voice_wants.append(want)
            return None
        if (self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]
                and len(parts) == 4 and parts[2] == "noise" and parts[3] in ("off", "low", "high")):
            self.last_heard = now
            self.noise_wants.append(parts[3])
            return None
        if (self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]
                and parts[2:] == ["drive0"]):
            self.releases += 1
            return now, "drive0"
        if (self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]
                and len(parts) == 4 and parts[2] == "gear" and parts[3] in ("0", "1", "2")):
            return now, "gear" + parts[3]
        if (self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]
                and len(parts) == 4 and parts[2] == "speed" and parts[3] in SPEEDS):
            return now, "speed" + parts[3]
        if (self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]
                and len(parts) == 5 and parts[2] == "set" and parts[4].isdigit()):
            # travel in cm (5..60), curve in tenths (10..40): the same bounds as TRAVEL= and CURVE=
            key, n = parts[3], int(parts[4])
            if (key == "travel" and 5 <= n <= 60) or (key == "curve" and 10 <= n <= 40):
                self.last_heard = now
                self.settings[key] = f"{key}{n}"
                return now, f"{key}{n}"
            return None
        if (self.peer is not None and peer == self.peer and parts[:2] == ["pan1", self.sid]
                and len(parts) > 2 and self.diag.read(parts[2:], now)):
            return None
        # Optional seventh field on a *single-use* pose challenge. No independent action
        # datagram to replay, and no combined tank and action command. Older apps send six.
        if len(parts) == 7 and parts[2] == "pose":
            name = parts[6]
            if (self.base is None or not self.generation or name not in COMMANDS
                    or (name != "horn" and parts[5] != "l0:0")
                    or not re.fullmatch(r"l-?[0-9]{1,3}:-?[0-9]{1,3}", parts[5])):
                return None
            got = super().read(self.sign(" ".join(parts[:6]).encode()), peer, now)
            if got and not self.paused:
                return got[0], ActionPose(got[1], name, self.accepted)
            return None
        drive = None
        if len(parts) == 6 and parts[2] == "pose" and parts[5].startswith("l"):
            match = LOOK_ANSWER.fullmatch(parts[5][1:])
            if match and match[4] is not None:
                kind = "mm" if match[3] else "stick"
                drive = (kind, int(match[4]), int(match[5]))
                if max(abs(drive[1]), abs(drive[2])) > (HAND_MM_MAX if match[3] else 1000):
                    raise Stop("Invalid drive answer")
                parts[5] = f"l{match[1]}:{match[2]}"
                data = self.sign(" ".join(parts).encode())   # verified above; the look part alone
        got = super().read(data, peer, now)
        if drive is not None and got and isinstance(got[1], tuple):
            self.driving += 1
            return got[0], (*got[1], drive)
        return got


class FpvWords(ComboWords):
    """Every FPV word, keys (k, (ch0, ch1, ch2)) or ComboWords' (k, (ch1, ch2)) and plain k.

    A fourth offset field identifies a stationary stunt. Its three axes must all be zero.
    Every word carries the speed gear in bits 56-57 and zero in bits 54-55 (the posture trigger,
    never sent). Words are built and audited for each allowed gear before anything is sent; the
    gear in use changes only through set_gear (FPV allows it with the wheels at zero)."""

    def __init__(self, media, ch1_offsets, ch2_offsets, steps, caps, gears=(GEAR_DEFAULT,),
                 gear=GEAR_DEFAULT):
        if not gears or any(g not in (0, 1, 2) for g in gears) or gear not in gears:
            raise WordStop("Unexpected standing FPV format")
        self.caps, self.gears, self.gear = caps, tuple(sorted(set(gears))), gear
        self.ch0_full, self.turn_full = CH0_FULL, max(TURN_FULL, max(ch1_offsets))
        super().__init__(media, ch1_offsets, ch2_offsets, steps)
        for g in self.gears:
            self.gear = g
            for k in (-steps, 0, steps):
                for d in (self.ch0_full, -self.ch0_full):
                    for a in (self.turn_full, -self.turn_full):
                        self[(k, (d, a, 0))]
            self[steps]
            self[-steps]
            for name in STUNTS:
                self[(NEUTRAL, (0, 0, 0, name))]
        self.gear = gear

    def set_gear(self, gear):
        if gear not in self.gears:
            raise WordStop("Gear not allowed")
        self.gear = gear

    def _key3(self, key):
        if isinstance(key, int):
            return key, (0, 0, 0)
        k, off = key
        if off == 0:
            return k, (0, 0, 0)
        if len(off) == 3:
            return k, tuple(off)
        return k, (0, *off)

    def __getitem__(self, key):
        if isinstance(key, tuple) and isinstance(key[1], tuple) and len(key[1]) == 4:
            # A stunt can only modify bits 50..53 of a level, stationary word. Keep these
            # words out of the ordinary drive cache, even for the same gear and pitch.
            k, (drive, turn, pan, name) = key
            if name not in STUNTS or k != NEUTRAL or (drive, turn, pan) != (0, 0, 0):
                raise WordStop("Unexpected FPV action")
            jump, flip = STUNTS[name]
            base = self[k]
            hb = self.media.RcHeartbeat.unpack(base)
            hb.jump_cmd, hb.flip_cmd = jump, flip
            word = hb.pack()
            expected = int.from_bytes(base, "little") | (jump << 50) | (flip << 51)
            if word != expected.to_bytes(8, "little"):
                raise WordStop("Unexpected FPV action format")
            return word
        k, (d, a, b) = self._key3(key)
        g = self.gear
        if (g, k, d, a, b) in self.cache:
            return self.cache[(g, k, d, a, b)]
        if (g not in self.gears or not -self.steps <= k <= self.steps or abs(d) > self.ch0_full
                or abs(a) > self.turn_full or b not in self.ch2):
            raise WordStop("Unexpected standing FPV format")
        word = self.media.RcHeartbeat(ch3=CENTRE+k, nav_flag=g, max_speed=0, ch0=1000+d,
                                      ch1=1000+a, ch2=1000+b).pack()
        base = (1000 | 1000 << 11 | 1000 << 22 | (CENTRE+k) << 33 | 31 << 39 | 16 << 45 | g << 56)
        if word != (base + d + (a << SHIFTS[1]) + (b << SHIFTS[2])).to_bytes(8, "little"):   # ch0: bits 0-10
            raise WordStop("Unexpected standing FPV format")
        if (int.from_bytes(word, "little") >> 54) & 3:
            raise WordStop("Posture trigger bits set")
        hb = self.media.RcHeartbeat.unpack(word)
        if (hb.ch0 != 1000+d or hb.ch1 != 1000+a or hb.ch2 != 1000+b or hb.ch3 != CENTRE+k
                or hb.nav_flag != g or hb.max_speed != 0 or hb.roll != 31 or hb.height != 16
                or any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                        hb.jump_mode, hb.third_person_mode, hb.no_liveview))):
            raise WordStop("Unexpected standing FPV format")
        self.cache[(g, k, d, a, b)] = word
        return word

    def items(self):
        """Every audited word, each gear's: ((k, offsets), word); keys repeat across gears."""
        return [((k, (d, a, b) if d else (a, b)), w) for (g, k, d, a, b), w in self.cache.items()]

    def __iter__(self):
        return iter([key for key, _ in self.items()])


def mix(left_mm, right_mm, travel_mm=TRAVEL_MM, curve=CURVE, dead=DEAD_MM, straight=STRAIGHT):
    """Two hands' pushes (mm, away positive) to throttle y and turn x in -1...1.

    The mix comes first and the curve after, on each axis (the practice run of 21 December: with
    the curve on each hand, the hand that moved further won, so a spin backed away). Equal and
    opposite pushes spin with no throttle, equal pushes go straight, and a turn under STRAIGHT of
    the throttle is dropped so a slightly uneven straight push does not drift."""
    l, r = (math.copysign(max(0., abs(v) - dead), v) for v in (left_mm, right_mm))
    y_mm, x_mm = (l + r)/2, (l - r)/2
    if abs(x_mm) < straight*abs(y_mm):
        x_mm = 0.
    span = max(1., travel_mm - dead)
    return tuple(math.copysign(min(1., abs(v)/span)**curve, v) if v else 0. for v in (y_mm, x_mm))


def shape(mm, travel_mm=TRAVEL_MM, curve=CURVE, dead=DEAD_MM):
    """One hand's push (mm, away from you positive) to -1...1: dead zone, then push**curve."""
    size = (abs(mm) - dead)/max(1., travel_mm - dead)
    if size <= 0:
        return 0.
    return math.copysign(min(1., size)**curve, mm)


def counts(value, full, dead):
    """-1...1 to channel counts: past Beni's dead band at once, then evenly to full."""
    if not value:
        return 0
    return int(math.copysign(round(dead + abs(value)*(full - dead)), value))


class FpvGate:
    """ch0 and ch1 for this heartbeat, or zero, with every reason counted. No leash, path cap or
    speed stop. Rises over RISE_S at most, falls at once."""

    def __init__(self, caps, travel_mm=TRAVEL_MM, curve=CURVE, ch0_full=CH0_FULL, turn_full=TURN_FULL,
                 forward_start=FORWARD_START, back_start=BACK_START):
        self.caps, self.travel_mm, self.curve = caps, travel_mm, curve
        self.forward_start, self.back_start = forward_start, back_start
        self.ch0_full, self.turn_full = ch0_full, turn_full
        self.zeroed = {}
        self.travel = 0.              # net signed metres (logged only)
        self.path = 0.                # metres driven (logged only)
        self.out = (0, 0)
        self.last = None
        self.peak = (0, 0)
        self.speed_map = None         # fpv_speed.SpeedMap while the gear in use is Sport

    def integrate(self, dt, speed_cm_s):
        if speed_cm_s is not None and 0 < dt < .5:
            self.travel += speed_cm_s/100*dt
            self.path += abs(speed_cm_s)/100*dt

    def want(self, drive):
        """("mm", left, right) from Beni Nod 7 or ("stick", throttle, turn) from Beni Nod 6."""
        kind, a, b = drive
        if kind == "mm":
            y, x = mix(a, b, self.travel_mm, self.curve)
        else:
            y, x = (math.copysign(min(1., abs(v)/1000)**self.curve, v) if v else 0. for v in (a, b))
        c = self.caps
        start = self.forward_start if y > 0 else self.back_start
        if y > 0 and self.speed_map is not None:
            # Sport, forward: today's speed for the first 70% of the push, Sport full at the tip
            ch0 = c.forward_sign*self.speed_map.counts(y**(1/self.curve))
        else:
            ch0 = c.forward_sign*counts(y, self.ch0_full, max(0, start))
        ch1 = c.turn_sign*counts(x, self.turn_full, max(0, c.ch1_dead)) if c.ch1_max else 0
        return ch0, ch1

    def drive(self, now, command, problem=None):
        """command: (Mac time of the answer, drive) or None. problem: a reason for zero."""
        reason = None
        if command is None:
            reason = "no command"
        elif problem:
            reason = problem
        elif not 0 <= now - command[0] <= COMMAND_AGE:
            reason = "command late"
        if reason:
            self.zeroed[reason] = self.zeroed.get(reason, 0) + 1
            self.out, self.last = (0, 0), now
            return 0, 0, reason
        want = self.want(command[1])
        dt = .02 if self.last is None else max(0., min(.05, now - self.last))
        self.last = now
        out = []
        for w, o, full in zip(want, self.out, (self.ch0_full, self.turn_full)):
            if o and w and (w > 0) != (o > 0):
                out.append(0)                          # reversals go through zero
            elif w == 0 or abs(w) <= abs(o):
                out.append(w)                          # less is at once
            else:
                rise = max(1, round(full*dt/RISE_S))
                out.append(int(math.copysign(min(abs(w), abs(o) + rise), w)))
        self.out = tuple(out)
        self.peak = tuple(max(p, abs(v)) for p, v in zip(self.peak, self.out))
        return self.out[0], self.out[1], None


LATE_ZERO_S = .06              # s of zero wheels after a robot packet read late
HAND_AFTER = .8                # s after the pinch ends that the hand still owns the wheels


class DriveLook(look.LookFollow):
    """COMBO head look, with the wheels from the hands while they pinch.

    While the hands own the wheels (and HAND_AFTER after, for the turn still in the picture) the
    body's measured heading is held, so head look moves only the pan and tilt and the hands' turn
    becomes the new straight ahead: letting go never turns Beni back."""

    def __init__(self, caps, travel_mm=TRAVEL_MM, curve=CURVE, gear=GEAR_DEFAULT, starts=None,
                 gears=(GEAR_DEFAULT,), **kw):
        super().__init__(**kw)
        self.caps, self.gear, self.gears = caps, gear, tuple(gears)
        self.actions = None            # attached by the paired FPV runner only
        self.words = None              # FpvWords, for a gear change from the headset
        self.gear_log = [(0., gear)]   # (Mac time, gear) at each change
        self.gear_refused = 0
        fs, bs = starts or (FORWARD_START, BACK_START)
        self.gate_ = FpvGate(caps, travel_mm, curve, forward_start=fs, back_start=bs)
        self.silent = SILENT_S
        self.freeze_when_lost = True   # no headset: hold the look where it was (never level)
        self.armed = False             # drive only after an answer with no pinch in this follow
        self.drive_cmd = None          # (Mac time of the answer's challenge, drive)
        self.wheels = (0, 0)
        self.reasons = []
        self.drive_log = []            # (Mac time, (ch0, ch1), drive or None)
        self.rows_seen = 0
        self.speeds = []
        self.hand_until = None
        self.hold_body = None
        self.hand_seconds = 0.
        self.last_drive = None
        self._watch_set = False
        self._soft = False
        self.pauses = []               # (Mac time, why, values): head look left the body alone
        self.late_packets = []         # (Mac time, ms waited): robot packets read late
        self.late_until = None
        self.look_pause_until = None
        self.last_picture = None
        # top speed: Fast drives forward pushes in Sport (fpv_speed); the gear changes only on a
        # heartbeat whose throttle is zero
        from . import fpv_speed
        self.base_gear = gear
        self.speed_box = {"speed": SPEED_DEFAULT}
        self.speed_map = None         # SpeedMap, set by the run (None: Normal only)
        self.sport_off = None         # why Fast stays in Standard this run, if it does
        self.samples = fpv_speed.Samples()
        self.sport_words = 0          # heartbeats sent in Sport
        self.look_turn_in_sport = 0   # must stay 0
        self.steady_first = False     # after a tilt or lean fault: level for STEADY_S first
        self.waiting_steady = False
        self.steady_since = None
        add = self.yaw.add

        def picture(t, record):        # every picture from Beni, matched or not
            self.last_picture = t
            return add(t, record)
        self.yaw.add = picture

    def prompt(self, now=None):
        if self.phase == "done":
            return "fpvDone" if self.complete else "halt"
        return FPV_HEADSET.get(self.phase, "halt")

    def tag_flags(self, now):
        # the chosen gear (a forward push in Fast drives in Sport underneath; the app shows the choice)
        return (FLAG_LOOK_PAUSED if self.look_paused(now) else 0) | (self.base_gear << GEAR_SHIFT)

    def setting(self, value, now):
        """The app's travel (cm of push for full speed) or curve (tenths), at any time."""
        if value.startswith("travel"):
            self.gate_.travel_mm = int(value[6:]) * 10
        else:
            self.gate_.curve = int(value[5:]) / 10
        self.setting_log = getattr(self, "setting_log", []) + [(now, value)]

    def want_gear(self, gear, now):
        """The headset asked for a gear. Allowed gears only, and only with the wheels at zero."""
        if gear == self.gear:
            return True
        if (gear not in self.gears or self.wheels != (0, 0) or self.words is None
                or (gear == 2 and not getattr(self, "sport_base", False))):
            self.gear_refused += 1
            return False
        if self.actions and self.actions.holding(now):
            self.gear_refused += 1
            return False
        self.words.set_gear(gear)
        self.gear = self.base_gear = gear
        self.gear_log.append((now, gear))
        return True

    def fast(self):
        return (self.speed_box.get("speed") == "fast" and self.speed_map is not None
                and self.sport_off is None and self.words is not None and 2 in self.gears
                and 2 in getattr(self.words, "gears", ()))

    def _gear_for(self, now, cmd, allowed):
        """Sport for a forward push in Fast, else the base gear. Changes only when the last
        heartbeat's throttle was zero; that heartbeat then also carries zero wheels."""
        target = self.base_gear
        if self.fast() and cmd is not None and allowed:
            kind, a, b = cmd[1]
            y = (a + b)/2 if kind == "mm" else a
            if y*self.caps.forward_sign > 0 and self.gate_.want(cmd[1])[0]*self.caps.forward_sign > 0:
                target = 2
        # only after the throttle has been zero for GEAR_ZERO_S, so a zero heartbeat went out in
        # the old gear; the new gear then also starts with GEAR_ZERO_S of zero (request)
        zero = getattr(self, "zero_since", None)
        if target == self.gear or (target == 2 and self.gate_.out[0] != 0):
            return False                  # (Fast chosen mid-push: Standard until the next zero)
        self.gear_pending = True          # wheels stay at zero until the gear has changed
        if self.gate_.out[0] != 0 or zero is None or now - zero < GEAR_ZERO_S:
            return False
        self.words.set_gear(target)
        self.gear = target
        self.gear_log.append((now, target))
        return True

    def pose(self, stamp, value, now):
        if value == "drive0":
            self.drive_cmd = None
            return
        if isinstance(value, str) and value.startswith("gear"):
            self.want_gear(int(value[4:]), now)
            return
        if isinstance(value, str) and value.startswith("speed"):
            if value[5:] in SPEEDS and self.speed_box.get("speed") != value[5:]:
                self.speed_box["speed"] = value[5:]
                self.note(now, f"top speed {value[5:]}")
                from .fpv_clean import remember
                remember(value[5:], key="speed")
            return
        if isinstance(value, str) and value.startswith(("travel", "curve")):
            self.setting(value, now)
            return
        if self.actions:
            value = self.actions.pose(value)
        if isinstance(value, tuple) and len(value) == 3:
            pitch, yaw, drive = value
            # After a reconnect the hands must let go and pinch again: a pinch held through the
            # gap never drives the new follow.
            self.drive_cmd = (stamp, drive) if self.armed else None
            value = (pitch, yaw)
        else:
            self.drive_cmd = None       # a plain answer or a lost pose: the hands are not pinched
            if self.phase == "follow" and isinstance(value, tuple):
                self.armed = True
        super().pose(stamp, value, now)

    def late_packet(self, now, waited):
        """A robot packet read late (DELAY_LIMIT): the wheels go to zero for LATE_ZERO_S, it is
        logged, and the run carries on (live run of 21 December: one late read ended a segment)."""
        if len(self.late_packets) < 5000:
            self.late_packets.append((now, round(waited*1000, 1)))
        self.late_until = now + LATE_ZERO_S

    def hand(self, now):
        return self.hand_until is not None and now < self.hand_until

    def look_paused(self, now):
        return self.look_pause_until is not None and now < self.look_pause_until

    def tick(self, now, watch):
        if not self._watch_set:
            watch.travel_stop = False           # no 0.30 m marks stop
            watch.speed_limit = math.inf        # no travelling-speed rule
            watch.wheel_limit = math.inf        # no wheel-speed stop
            self._watch_set = True
        rows = watch.rows
        for i in range(max(1, self.rows_seen), len(rows)):
            t0, t1, v0, v1 = rows[i-1][0], rows[i][0], rows[i-1][4], rows[i][4]
            if self.phase == "follow" and v0 is not None and v1 is not None:
                self.gate_.integrate(t1 - t0, (v0 + v1)/2)
            if v1 is not None:
                self.speeds.append(v1)
                if self.phase == "follow":
                    self.samples.row(t1, v1)
        self.rows_seen = len(rows)
        if self.phase == "check" and self.steady_first and not self._steady(now, rows):
            self.waiting_steady = True
            self.began = now               # no 12 s give-up while Beni settles
            return
        self.waiting_steady = False
        if self.phase == "follow" and self.hand(now) and self.combo:
            body = self.yaw.value - self.turn.model(now)
            if self.hold_body is None:
                self.hold_body = body
            self.yaw.value = self.hold_body + self.turn.model(now)
        else:
            self.hold_body = None
        super().tick(now, watch)

    def _steady(self, now, rows):
        """Pitch and roll within STEADY_DEG of level for STEADY_S (the live run of 21 December:
        resuming every 2 s into a Beni still wobbling 29 degrees)."""
        last = rows[-1] if rows else None
        if (last is None or last[5] is None or last[6] is None
                or abs(last[5]) > STEADY_DEG*10 or abs(last[6]) > STEADY_DEG*10):
            self.steady_since = None
            return False
        if self.steady_since is None:
            self.steady_since = now
            self.note(now, "waiting for Beni to steady")
        if now - self.steady_since < STEADY_S:
            return False
        self.steady_first = False
        self.note(now, "Beni steady: resuming")
        return True

    def halt(self, now, reason, **values):
        if not self._soft:
            return super().halt(now, reason, **values)
        # A doubt in the picture-measured turn: leave the body alone a while, never end the run.
        self.pauses.append((now, reason, values))
        self.look_pause_until = now + LOOK_PAUSE
        self.episode, self.late_suspect = None, None
        self.late_checked = self.turn.centred_at
        self.turn.wheels.enabled = False
        self.offset = self.turn.centre(now)

    def _turn_stops(self, now, watch):
        if self.hand(now) or self.look_paused(now):   # the hands drive, or a pause runs
            self.episode = None
            self.late_suspect = None
            self.late_checked = self.turn.centred_at
            return
        yaw_stop = abs(self.yaw.value) > look.YAW_STOP
        self._soft = not yaw_stop                     # 90 degrees from the start still stops
        try:
            super()._turn_stops(now, watch)
        finally:
            self._soft = False

    def frame_offset(self):
        return self.actions.offset(self) if self.actions else self.offset

    def request(self, now):
        if self.actions:
            self.actions.update(self, now)
            if self.phase == "follow" and self.actions.holding(now):
                # The Moves panel owns the look as well as the hands. Looking down at a
                # button must never steer the chassis. Leaving requires a new plain pose.
                self.armed = False
                self.drive_cmd = None
                self.gate_.drive(now, None)
                self.wheels = (0, 0)
                if getattr(self, "zero_since", None) is None:
                    self.zero_since = now
                base = getattr(self, "base_gear", self.gear)
                if (self.words is not None and self.gear == 2 and base != 2
                        and now - self.zero_since >= GEAR_ZERO_S):
                    self.words.set_gear(base)      # back to Standard before any move
                    self.gear = base
                    self.gear_log.append((now, base))
                pitch, pan = self.actions.pose_offsets(now, self.turn.table)
                # Re-centre at the usual follow rate. An accepted stunt is already
                # within one idle dither count and needs exact neutral on its first word.
                delta = pitch - self.k
                if delta and (self.moved is None or now - self.moved >= PERIOD - 1e-9
                              or self.actions.active in STUNTS):
                    self.k += max(-FOLLOW_STEP, min(FOLLOW_STEP, delta))
                    self.moved = now
                self.offset = self.turn.stationary(now, pan)
                return self.k
        cmd = self.drive_cmd
        fresh = cmd is not None and 0 <= now - cmd[0] <= COMMAND_AGE
        moving = fresh and any(cmd[1][1:])
        if moving and self.phase == "follow":
            if self.last_drive is not None:
                self.hand_seconds += min(.05, max(0., now - self.last_drive))
            self.last_drive = now
            self.hand_until = now + HAND_AFTER
        else:
            self.last_drive = None
        if self.combo:                  # the hands own the wheels; a pause keeps head look off them
            self.turn.wheels.enabled = (not self.hand(now) and not self.look_paused(now)
                                        and self.gear != 2)       # never a look turn in Sport
        k = super().request(now)
        allowed = (k is not None and self.phase == "follow" and not self.reason and not self.lost
                   and not self.gap)
        problem = None
        self.gear_pending = False
        if self.words is not None and self._gear_for(now, cmd if fresh else None, allowed):
            self.gear_zero_until = now + GEAR_ZERO_S
            self.gear_pending = False
        if self.gear_pending or (getattr(self, "gear_zero_until", None) is not None
                                 and now < self.gear_zero_until):
            problem = "gear change"            # the new gear goes out with zero wheels first
        self.gate_.speed_map = self.speed_map if self.gear == 2 else None
        if problem:
            pass
        elif self.caps.practice:
            problem = "practice only"
        elif self.late_until is not None and now < self.late_until:
            problem = "late robot packet"
        elif self.last_picture is None or not 0 <= now - self.last_picture <= FROZEN_S:
            problem = "picture frozen"
        ch0, ch1, why = self.gate_.drive(now, cmd if cmd is not None and allowed else None, problem)
        if why and (not self.reasons or self.reasons[-1][1] != why):
            self.reasons.append((now, why))
        self.wheels = (ch0, ch1)
        if ch0:
            self.zero_since = None
        elif getattr(self, "zero_since", None) is None:
            self.zero_since = now
        self.samples.command(now, ch0*self.caps.forward_sign, ch1, self.gear)
        if self.gear == 2:
            self.sport_words += 1
            if self.combo and self.turn.wheels.enabled:
                self.look_turn_in_sport += 1
        if ch0 or ch1:
            pan = self.offset[1] if isinstance(self.offset, tuple) else 0
            self.offset = (ch0, ch1, pan)
        if len(self.drive_log) < 200000:
            self.drive_log.append((now, self.wheels, None if cmd is None else cmd[1]))
        return k


FLAG_DIM_OFF, FLAG_DIM_DARK = 32, 64           # the room around the picture (default semi-dark)
RATES = (60, 30, 20, 15)       # pictures a second the weak-link control steps through
LOSS_DOWN, LOSS_UP = .25, .05  # share of sent pictures the headset did not show: step down / up
UP_AFTER = 3.                  # s of a clean link before a step back up


class PictureRate:
    """Weak link: fewer pictures a second while the headset reports pictures missing, back up after
    a clean stretch. Pose challenges and drive answers are small and go first regardless; only
    pictures are thinned. The JPEG quality is the decoder's and stays as set."""

    def __init__(self, top=JPEG_RATE):
        self.rates = [r for r in RATES if r <= top] or [top]
        self.index = 0
        self.last_sent = None
        self.window = None            # (Mac time, pictures sent, headset's shown count)
        self.clean_since = None
        self.log = []                 # [Mac time, pictures a second, loss share]

    @property
    def rate(self):
        return self.rates[self.index]

    def may_send(self, now):
        if self.last_sent is not None and now - self.last_sent < 1/self.rate - .002:
            return False
        self.last_sent = now
        return True

    def report(self, now, sent, shown):
        """Each headset 'nview' report: its shown count against the pictures sent meanwhile."""
        if self.window is None:
            self.window = (now, sent, shown)
            return
        t0, sent0, shown0 = self.window
        if now - t0 < 1.:
            return
        self.window = (now, sent, shown)
        out = sent - sent0
        if out < 5:
            return
        loss = max(0., 1 - (shown - shown0)/out)
        if loss > LOSS_DOWN and self.index + 1 < len(self.rates):
            self.index += 1
            self.clean_since = None
            self.log.append([round(now, 3), self.rate, round(loss, 2)])
        elif loss < LOSS_UP:
            self.clean_since = self.clean_since or now
            if now - self.clean_since >= UP_AFTER and self.index > 0:
                self.index -= 1
                self.clean_since = now
                self.log.append([round(now, 3), self.rate, round(loss, 2)])
        else:
            self.clean_since = None


class FpvRunner(look.LookRunner):
    """LookRunner with the weak-link picture rate."""

    def __init__(self, *a, top=JPEG_RATE, **kw):
        super().__init__(*a, **kw)
        self.rate = PictureRate(top)
        self.seen_feedback = 0
        if self.handset.base is not None:
            self.trial.actions = Actions(self.handset, self.watch, lambda: request_horn(self.link),
                                         practice=self.trial.practice)

    def step(self, now):
        packet = super().step(now)
        top = getattr(self.link, "top_speed", None)
        if top is not None and top.stage not in ("done", "off"):
            t = self.trial
            body = self.watch.feedback.latest.get(ROBOT_TOPIC)
            still = body is not None and abs(body[1].get("velocity") or 0) < 5
            rest = (t.phase == "follow" and not t.reason and t.wheels == (0, 0) and still
                    and not (t.actions and t.actions.active))
            top.step(now, rest, practice=getattr(t, "practice", False))
        if self.handset.base is not None:
            panel = self.handset.record_panel
            try:
                panel.update(self.handset, self.trial, getattr(self.link, "recorder", None), now)
            except Exception as exc:
                # A camera fault must never take down the heartbeat or hold a stale offer.
                if len(self.errors) < 20:
                    self.errors.append([round(now, 3), f"SD recording: {type(exc).__name__}"])
                panel.interrupt()
        return packet

    def close(self):
        try:
            self.handset.record_panel.interrupt()
        finally:
            super().close()

    def _pictures(self, now):
        while self.seen_feedback < len(self.feedback):
            entry = self.feedback[self.seen_feedback]
            self.seen_feedback += 1
            # Loss is the link's: pictures that arrived whole (BecomeBeni 31+), else shown. Nothing
            # counts until the headset shows pictures (before that the view is not open).
            t, shown = entry[0], entry[1]
            if shown == 0:
                continue
            arrived = entry[3] if len(entry) >= 7 else shown
            self.rate.report(t, self.sender.counts["pictures"], arrived)
        video = self.video
        newest = video.newest

        def thinned():
            got = newest()
            return got if got is not None and self.rate.may_send(now) else None
        video.newest = thinned
        try:
            super()._pictures(now)
        finally:
            video.newest = newest
FORWARD_RESULT = "forward.json"


def options(answer):
    """FPV [GEAR=SOFT|STANDARD|SPORT] [TRAVEL=cm] [CURVE=] [RATE=30|60] [DIM=OFF|SEMI|DARK]."""
    out = dict(gear=GEAR_DEFAULT, travel_mm=TRAVEL_MM, curve=CURVE, rate=JPEG_RATE, dim="SEMI",
               walls=True)
    for word in (answer or "FPV").strip().upper().split()[1:]:
        key, _, text = word.partition("=")
        try:
            if key == "GEAR" and text in GEARS:
                out["gear"] = GEARS[text]
            elif key == "TRAVEL" and 5 <= float(text) <= 60:
                out["travel_mm"] = round(float(text)*10)
            elif key == "CURVE" and 1 <= float(text) <= 4:
                out["curve"] = float(text)
            elif key == "RATE" and text in ("30", "60"):
                out["rate"] = int(text)
            elif key == "DIM" and text in ("OFF", "SEMI", "DARK"):
                out["dim"] = text
            elif key == "WALLS" and text in ("ON", "OFF"):
                out["walls"] = text == "ON"     # the headset's invisible pinch walls
            elif key == "SPEED" and text.lower() in SPEEDS:
                out["speed"] = text.lower()     # top speed (remembered): NORMAL or FAST
            elif key == "SPEEDSET" and text in ("ON", "OFF"):
                out["speedset"] = text == "ON"  # OFF: never raise Beni's own top-speed setting
            elif key == "NOISE" and text in ("OFF", "LOW", "HIGH"):
                out["noise"] = text.lower()     # Beni's own noise taken out (remembered)
            elif key == "BENI":
                import ipaddress
                ip = ipaddress.IPv4Address(text)        # Beni's address on the home Wi-Fi
                if not ip.is_private or ip.is_loopback:
                    raise ValueError
                out["beni"] = str(ip)
            else:
                raise ValueError
        except ValueError:
            raise Stop(f"FPV does not take {word}. Try FPV, GEAR=SOFT, GEAR=SPORT, TRAVEL=20,"
                       " CURVE=2, RATE=30, DIM=DARK, WALLS=OFF, NOISE=HIGH, SPEED=NORMAL, SPEEDSET=OFF or BENI=192.168.1.50.") from None
    if "beni" in out:
        from . import pilot
        pilot.remember(out["beni"])                     # tried first, before any sweep
    return out


def starts_found(forward):
    """(forward start, backward start) counts: FORWARD 2's numbers when it wrote them, else the
    23:52 measurements."""
    f = forward or {}
    fs, bs = f.get("forward_start"), f.get("back_start")
    ok = lambda v: isinstance(v, (int, float)) and 20 <= v <= 600   # noqa: E731
    return (int(fs) if ok(fs) else FORWARD_START), (int(bs) if ok(bs) else BACK_START)


def sport_unlocked(folder, forward):
    """Sport only after CALIBRATE ran in Sport: TURN 1's Sport curve and FORWARD 2's Sport pushes."""
    from . import standing_turnrate as tr
    return bool((forward or {}).get("sport_ok")) and tr.load(folder, gear=2) is not None


def forward_found(folder):
    """FORWARD's result from the lasting store (or the folder), or None."""
    from . import standing_turn as st
    try:
        return json.loads(st.calibration_path(folder, FORWARD_RESULT).read_text())
    except (OSError, ValueError):
        return None


class FpvView(look.LookView):
    title = "FPV"
    scope = "headset standing look and drive"
    supervised = True                  # BecomeBeni: reconnects, no code, ends only on Stop/Return

    @property
    def runner_class(self):
        return FpvRunner
    prefix = "Beni-fpv-"
    question = "\nType FPV, or Return to cancel > "

    def __init__(self, folder):
        super().__init__(folder)
        self.caps = hd.load_caps(folder)
        self.opts = options("FPV")
        self.forward = forward_found(folder)
        self.speed_box = {"speed": SPEED_DEFAULT}     # shared with each segment's trial and the opts
        self.sport_off = None         # set for the rest of the run by a fault while in Sport

    def intro(self):
        c, o = self.caps, self.opts
        drive = ("PRACTICE: no wheels from the hands (no TURN 1 numbers)." if c.practice else
                 f"Push {o['travel_mm']/10:.0f} cm for full speed (whole drive and turn range,"
                 f" curve {o['curve']:g}: half the push gives {0.5**o['curve']:.0%}).")
        names = {v: k.title() for k, v in GEARS.items()}
        fs, bs = self.starts
        gear = (f"Gear {names[o['gear']]} (the headset can change it while the wheels are stopped;"
                f" Sport {'unlocked' if 2 in self.gears else 'locked until CALIBRATE ran in Sport'}).")
        start = f"Wheels start at {fs} counts forward, {bs} back."
        return [
            "BecomeBeni: look around to aim Beni (tilt, head pan, body turn). To drive, pinch with",
            "BOTH hands anywhere and push them away from you (forward) or pull back; one forward and",
            "one back turns. Let go of either pinch to stop. No pad to look at, no Start button.",
            drive, f"{gear} {start}  {c.why}",
            "Release the controls for Horn or Moves. Only confirm a move on clear, level ground",
            "with someone on site. Stop cannot recall a stunt already triggered.",
            "No leash, path cap or speed stop. Clear floor, nobody near the wheels, phone in hand.",
            "Return here or Stop in the headset ends: wheels zero at once, Beni levels, then let go.",
        ]

    @property
    def starts(self):
        return starts_found(self.forward)

    @property
    def gears(self):
        # Sport for Fast top speed: no
        # calibration lock in FPV; the run measures Sport as it drives (fpv_speed)
        return (0, 1, 2)

    @property
    def sport_base(self):
        """Sport for everything, head look turns included: only after CALIBRATE ran in Sport."""
        return sport_unlocked(self.folder, self.forward)

    def parse(self, answer):
        self.opts = options(answer)
        if self.opts["gear"] == 2 and not self.sport_base:
            raise Stop("Sport as the whole-run gear is locked until CALIBRATE has run in Sport (head look"
                       " turns need its curve). Fast top speed already drives forward pushes in Sport.")
        from .fpv_clean import remember, remembered
        if "speed" in self.opts:
            remember(self.opts["speed"], key="speed")
        self.speed_box["speed"] = remembered(key="speed", choices=SPEEDS, default=SPEED_DEFAULT)
        self.turn_gear = self.opts["gear"]          # look turns with this gear's TURN 1 curve
        return super().parse("HEADLOOK")

    def _words(self, media):
        self.words = FpvWords(media, self.cal.offsets(), self.table.offsets(), look.FOLLOW_STEPS,
                              self.caps, gears=self.gears, gear=self.opts["gear"])
        if self.trial is not None:
            self.trial.words = self.words
        return self.words

    def make_headset(self, key):
        return FpvHeadset(key)

    def make_trial(self, lead, gain):
        o = self.opts
        self.trial = DriveLook(self.caps, o["travel_mm"], o["curve"], gear=o["gear"], starts=self.starts,
                               gears=self.gears, lead=lead, gain=gain, cal=self.cal,
                               turning=self.turning, kp=self.kp, rate_max=self.rate_max,
                               pan_table=self.table)
        self.trial.practice = getattr(self, "practice", False)
        self.trial.words = getattr(self, "words", None) or (self.frames if isinstance(self.frames, FpvWords)
                                                            else None)
        from . import fpv_speed
        from .standing_turn import CAL_STORE
        standard, sport, ignored = fpv_speed.tables(fpv_speed.load(CAL_STORE), getattr(self, "beni_cap", None))
        self.trial.speed_box = self.speed_box
        self.trial.sport_base = self.sport_base
        self.trial.speed_map = fpv_speed.SpeedMap(standard, sport, start=self.starts[0], curve=o["curve"])
        self.trial.sport_off = self.sport_off or ("Beni ignored Sport (it drove no faster)" if ignored else None)
        # the controls window says when Fast is off for the run, and why
        self.speed_box["fast_off"] = (None if not self.trial.sport_off else
                                      "no_faster" if "no faster" in self.trial.sport_off else "fault")
        dim = dict(OFF=FLAG_DIM_OFF, SEMI=0, DARK=FLAG_DIM_DARK)[o["dim"]]
        flags = self.trial.tag_flags
        self.trial.tag_flags = lambda now: flags(now) | dim
        return self.trial

    def link(self, send, identity, watch, runtime):
        link = super().link(send, identity, watch, runtime)
        link.offset = self.trial.frame_offset
        # Practice supplies its own link, with no robot or recording device.
        try:
            from .fpv_recording import Recorder
            link.recorder = Recorder(link)
        except Exception as exc:
            self.trial.note(time.monotonic(), f"SD recording unavailable: {type(exc).__name__}")
        try:
            from .fpv_params import TopSpeed
            from .fpv_replies import Replies
            link.replies = Replies(link)
            if not getattr(self, "practice", False):
                link.top_speed = getattr(self, "top_speed_done", None) or TopSpeed(
                    link, allow_set=self.opts.get("speedset", True))
                link.top_speed.link = link       # a rejoin's new link; a finished one does nothing
        except Exception as exc:
            self.trial.note(time.monotonic(), f"top speed setting unavailable: {type(exc).__name__}")
        return link

    def runner(self, handset, trial, watch, sock, make_link):
        from . import video_measure as vm
        from . import standing_view as view
        made = super().runner(handset, trial, watch, sock, make_link)
        log = self.folder / f"{self.prefix}{self.stamp}-decoder.log"
        rate = self.opts["rate"]
        self.video = view.Video(lambda: vm.LiveDecoder(log, jpeg=True, on_shift=trial.yaw.add,
                                                       jpeg_rate=rate))
        made.video = self.video
        return made

    printed = 0.

    def line(self, runner, now):
        """One console line a second while FPV runs: the wheels and the headset's hand report."""
        if now - self.printed < 1. or self.trial is None or self.trial.phase not in ("center", "follow"):
            return None
        self.printed = now
        t, diag = self.trial, getattr(runner.handset, "diag", None)
        hands = diag.summary() if diag is not None else ""
        voice = getattr(self, "voice_line", None)
        return (f"  {t.phase:7} ch0 {t.wheels[0]:+5d} ch1 {t.wheels[1]:+5d}  {hands}"
                + (f"  {voice()}" if voice else ""))

    def report(self, runner, watch, trial):
        out = super().report(runner, watch, trial)
        origin = trial.began or 0.
        diag = getattr(runner.handset, "diag", None)
        out["hands"] = diag.report(origin) if diag is not None else None
        rate = getattr(runner, "rate", None)
        out["picture_rate"] = dict(final=rate.rate, steps=rate.log) if rate is not None else None
        out["caps"] = dict(vars(self.caps), top_cm_s=self.caps.top_cm_s, top_deg_s=self.caps.top_deg_s)
        out["fpv_options"] = dict(self.opts)
        out["gear"], out["gears_allowed"] = trial.gear, list(trial.gears)
        out["gear_ms"] = [[round((t-origin)*1000) if t else 0, g] for t, g in trial.gear_log]
        out["gear_refused"] = trial.gear_refused
        from . import fpv_speed
        from .standing_turn import CAL_STORE
        fault = None
        if (trial.reason and any(w in trial.reason for w in TILT_FAULTS)
                and any(g == 2 for t, g in trial.gear_log[-3:]) and trial.gear == 2):
            fault = trial.reason
            self.sport_off = f"fault while in Sport: {trial.reason}"
        top = getattr(getattr(runner, "link", None), "top_speed", None)
        if top is not None:
            out["beni_top_speed_setting"] = top.summary()
            if top.stage in ("done", "off"):
                self.top_speed_done = top        # once per Mac run, not per segment
            if top.cap is not None:
                self.beni_cap = top.cap
        replies = getattr(getattr(runner, "link", None), "replies", None)
        out["command_replies"] = replies.log[:200] if replies is not None else None
        actions = getattr(trial, "actions", None)
        if actions is not None:
            out["moves"] = actions.moves_report(watch, runner, origin)
        if getattr(self, "practice", False):
            speed = fpv_speed.summary({}, trial.samples)
        else:
            speed = fpv_speed.save(CAL_STORE, trial.samples, fault, getattr(self, "beni_cap", None))
        m = trial.speed_map
        out["top_speed"] = dict(setting=trial.speed_box.get("speed"), sport_off=trial.sport_off or self.sport_off,
                                sport_heartbeats=trial.sport_words, look_turns_in_sport=trial.look_turn_in_sport,
                                map_assumed=bool(m and m.assumed),
                                map_counts={f"{p:.1f}": m.counts(p) for p in (.2, .4, .6, .7, .8, .9, 1.)} if m else None,
                                **speed)
        out["starts_counts"] = dict(forward=trial.gate_.forward_start, back=trial.gate_.back_start)
        out["drive_zeroed"] = trial.gate_.zeroed
        out["drive_peak_counts"] = list(trial.gate_.peak)
        out["drive_reasons_ms"] = [[round((t-origin)*1000), w] for t, w in trial.reasons[:2000]]
        out["drive_ms"] = [[round((t-origin)*1000), list(w), None if c is None else list(c)]
                           for t, w, c in trial.drive_log[::5][:20000]]
        out["look_pauses_ms"] = [[round((t-origin)*1000), w, v] for t, w, v in trial.pauses[:500]]
        out["travel_m"], out["path_m_driven"] = round(trial.gate_.travel, 3), round(trial.gate_.path, 3)
        out["pinch_releases"] = getattr(runner.handset, "releases", None)
        out["drive_answers"] = getattr(runner.handset, "driving", None)
        out["hand_seconds"] = round(trial.hand_seconds, 1)
        obstacles = [r[11] for r in watch.rows if len(r) > 11 and r[11] is not None]
        out["obstacle_cm"] = dict(min=min(obstacles), max=max(obstacles)) if obstacles else None
        try:
            gate = trial.gate_
            out["drive_response"] = hd.drive_response(
                trial.drive_log, watch.rows, self.caps.ch0_dead or 1, self.caps.forward_sign,
                starts={"forward": gate.forward_start, "backward": gate.back_start})
        except Exception as exc:
            out["drive_response"] = dict(error=type(exc).__name__)
        return out


def run(folder, answer="FPV"):
    """FPV: stand Beni up if it is folded (audited STAND, after a countdown), then look and drive."""
    from . import standing_follow as follow
    from . import standing_posture as posture
    options(answer)                    # a typo stops here, before Beni is stood up
    print("FPV   •   Look and drive from Beni Nod")
    print("First the Mac reads Beni's status. Folded: it stands Beni up after a 3 second countdown")
    print("(keep 1 m clear). Already standing: nothing is sent and FPV starts straight away.")
    if not posture.run(folder, "STAND", ensure=True):
        print("Beni is not standing, so FPV did not start. Check Beni, then type FPV again.")
        return
    follow.run(folder, FpvView(folder), answer)
