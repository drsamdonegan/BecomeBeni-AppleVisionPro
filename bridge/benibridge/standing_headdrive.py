"""HEADDRIVE core: Codex's Tank requests from BecomeBeni turned into standing words.

Tank driving. BecomeBeni build 5 sends throttle = (L+R)/2 and yaw = (L-R)/2 from its Tank
hand mapping (thousandths, forward and right positive), with the deadman bit only while both hands
hold the drive grip, plus head pan and tilt (protocol v1, docs/PROTOCOL.md). Codex's Bridge and
SafetyController receive them unchanged. This module is the standing side:

  * caps from the Mac's own measurements: ch0 from DRIVE (drive-calibration.json, complete and
    under 12 h old, else no drive at all: practice only), ch1 from TURN 1;
  * the gate that zeroes ch0 and ch1 within one heartbeat;
  * the composer: one standing word, audited field by field before it is sent.

run() is the live link: the owner connection as in the other standing runs, Beni's pictures
forwarded to BecomeBeni as protocol v1 video, status at 10 Hz, and Codex's SafetyController on the
headset's controls (neutral claim, 150 ms watchdog, deadman). Plain HEADDRIVE drives only: ch2 at
centre, pitch level with the keep-alive. TILT and LOOK are refused until they are built.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

from .standing_nod import CENTRE, Stop

DRIVE_CALIBRATION = "drive-calibration.json"
CAL_AGE = float("inf")      # calibrations no longer expire
SPEED_CAP_CM_S = 30.          # first test: 0.3 m/s at full throttle
SLOWEST_CM_S = 5.             # the smallest throttle starts here, past the dead zone
TURN1_DEG_S_PER_COUNT = .12   # TURN 1 (20 December): about 8 deg/s at 80 counts, dead zone 25
TURN1_DEAD, TURN1_MAX = 25, 120
YAW_CAP_DEG_S = 30.           # without TURN 1's curve (capped at 120 counts, about 11 deg/s)
YAW_CURVE_DEG_S = 45.         # with TURN 1's curve: aim for this, never past its verified cap
COMMAND_AGE = .2              # seconds: an older headset command drives nothing
LEASH_M = 2.                  # net integrated signed travel from the start
PATH_M = 15.                  # total path driven
SPEED_STOP_CM_S = 100.        # any reading
TRAVELLING_EXTRA = 30.        # three readings above cap speed + this replace the standing 30 cm/s
TURN_EXPO = .6                # turn rate = top * stick**0.6
RISE_S = .5                   # zero to cap takes at least this long; decreases are immediate


@dataclass
class Caps:
    ch0_max: int = 0              # counts at full throttle; 0 = practice only
    ch0_dead: int = 0
    forward_sign: int = 1
    ch1_max: int = 0
    ch1_dead: int = 0
    why: str = ""
    cm_s_per_count: float = 0.
    fit_dead: float = 0.          # counts where the steady-speed line crosses zero (1 s DRIVE)
    curve: list = None
    turn_sign: int = 1
    turn_ok: bool = False         # TURN 1's own calibration (under 12 h): turning without DRIVE
    sticks: tuple = (1, -1)       # throttle directions allowed: +1 forward, -1 backward
    assumed: str = ""             # a direction driven from the other's mirror, not measured

    def ch1(self, yaw):
        """Thousandths of turn to ch1: by TURN 1's curve (even steps of rate), else linear."""
        if not yaw or not self.ch1_max:
            return 0
        if self.curve:
            from .standing_turnrate import counts_for
            # Half the stick turns at about two thirds of the top rate (
            # left turns felt very slow at half stick, 15 deg/s of 30).
            size = counts_for(self.curve, self.ch1_dead, (abs(yaw)/1000)**TURN_EXPO*self.top_deg_s)
            size = max(self.ch1_dead, min(self.ch1_max, round(size)))
            return int(self.turn_sign*math.copysign(size, yaw))
        return counts(yaw, self.ch1_max, self.ch1_dead)

    @property
    def top_cm_s(self):
        return round(max(0., self.ch0_max - self.fit_dead)*self.cm_s_per_count, 1)

    @property
    def top_deg_s(self):
        if self.curve:
            from .standing_turnrate import rate_at
            return round(rate_at(self.curve, self.ch1_dead, self.ch1_max), 1)
        return round(max(0, self.ch1_max - self.ch1_dead)*TURN1_DEG_S_PER_COUNT, 1)

    @property
    def practice(self):
        return self.ch0_max == 0 and not self.turn_ok

    @property
    def turn_only(self):
        return self.ch0_max == 0 and self.turn_ok


def load_caps(folder, now=None, speed_cap=SPEED_CAP_CM_S, yaw_cap=YAW_CAP_DEG_S):
    """Caps from DRIVE's file and TURN 1's numbers. No complete DRIVE under 12 h: practice only."""
    now = time.time() if now is None else now
    from . import standing_turnrate as tr
    turn = tr.load(folder, now)
    if turn is not None:
        dead = int(turn.get("dead_zone_counts") or TURN1_DEAD)
        want = math.ceil(tr.counts_for(turn["curve"], dead, YAW_CURVE_DEG_S))
        caps = Caps(ch1_max=max(dead, min(int(turn["verified_cap"]), want)), ch1_dead=dead,
                    curve=[[int(c), float(r)] for c, r in turn["curve"]], turn_sign=int(turn["sign"]),
                    turn_ok=True)
    else:
        ch1 = min(TURN1_MAX, TURN1_DEAD + math.ceil(yaw_cap/TURN1_DEG_S_PER_COUNT))
        caps = Caps(ch1_max=ch1, ch1_dead=TURN1_DEAD)
    try:
        data = json.loads(st.calibration_path(folder, DRIVE_CALIBRATION).read_text())
        age = now - float(data["time"])
    except (OSError, ValueError, KeyError, TypeError):
        caps.why = "No DRIVE calibration: no driving forward or back. Run DRIVE first."
        return _no_drive(caps)
    if not 0 <= age <= CAL_AGE:
        caps.why = "DRIVE calibration older than 12 h: no driving forward or back. Run DRIVE again."
        return _no_drive(caps)
    per, sign, dead = data.get("cm_s_per_count"), data.get("forward_sign"), data.get("dead_zone_counts")
    if not (data.get("usable") or data.get("complete")) or not per or sign not in (1, -1) or not dead:
        dirs = data.get("directions") or {}
        said = ", ".join(f"{k} {v}" for k, v in dirs.items())
        caps.why = "DRIVE gave no clean motion at two sizes" + (f" ({said})" if said else "") + \
            ": no driving forward or back."
        return _no_drive(caps)
    verified = tuple(int(x) for x in data.get("moving_stick") or () if int(x) in (1, -1))
    if verified and data.get("fit_dead_counts") is not None and float(data["fit_dead_counts"]) < 0:
        # 21:25: the steady speeds' line crossed zero below 0 counts (-100), which made the top
        # speed look like 8 cm/s at 120 counts while Beni actually did 16. Use the measured ratio.
        best = [(abs(r["offset"]), abs(r["steady_cm_s"])) for r in data.get("pulses", [])
                if r.get("steady_cm_s") and r.get("offset")
                and abs(r["offset"]) <= int(data.get("largest_clean_offset") or 0)
                and abs(r["steady_cm_s"]) >= 3]
        if best:                          # the largest clean push: speed there / its counts
            size, speed = max(best)
            per = speed/size
            data = dict(data, fit_dead_counts=0.)
    largest = int(data.get("largest_clean_offset") or 0) if data.get("usable") else int(
        data.get("largest_offset") or 0)
    fit_dead = data.get("fit_dead_counts") if (data.get("pulse_s") or 0) >= 1. else None
    if fit_dead is not None:
        caps.fit_dead = max(0., float(fit_dead))
        caps.ch0_max = max(0, min(largest, math.ceil(caps.fit_dead + speed_cap/per)))
        dead = min(int(dead), math.ceil(caps.fit_dead + SLOWEST_CM_S/per))   # lowest about 5 cm/s
    else:                             # the 0.4 s DRIVE: its slope through zero, as before
        caps.ch0_max = max(0, min(largest, math.ceil(speed_cap/per)))
    caps.ch0_dead = min(int(dead), caps.ch0_max)
    caps.forward_sign = sign
    caps.cm_s_per_count = per
    caps.why = (f"DRIVE {data.get('report')}: ch0 up to {caps.ch0_max} counts (about {caps.top_cm_s:.0f} cm/s),"
                f" ch1 up to {caps.ch1_max} counts.")
    if verified and set(verified) != {1, -1}:
        # no new DRIVE run before driving. The direction DRIVE did not
        # see move uses the measured one's mirror, with the same caps and every stop.
        assumed = "forward" if verified == (-1,) else "backward"
        caps.assumed = assumed
        caps.why += (f" {assumed.capitalize()} ASSUMED the same as the measured direction (DRIVE did"
                     f" not see it move); the report says if Beni does not move when asked.")
    if caps.top_cm_s < speed_cap - 1:
        caps.why += (f" Tested range reaches about {caps.top_cm_s:.0f} cm/s, short of {speed_cap:.0f}:"
                     " a DRIVE run with clear floor ahead would measure larger pushes.")
    return caps


def _no_drive(caps):
    if caps.turn_ok:
        caps.why += " TURNING ONLY: the hands turn Beni on the spot from TURN 1's numbers."
    else:
        caps.why += " No TURN 1 numbers either: practice only."
    return caps


def drive_response(log, rows, dead, forward_sign=1, delay=.6, starts=None):
    """Per direction: seconds ch0 was asked (past the dead zone) and the median speed Beni
    reported then, from delay after each start. Says plainly when Beni did not move. starts:
    {"forward": counts, "backward": counts} where Beni begins to roll; a push that never went
    clearly past it (under 1.5 times) is "push too small to judge", not "did not move"."""
    out = {}
    for name, sign in (("forward", 1), ("backward", -1)):
        asked, speeds, since, peak = 0., [], None, 0
        for (t0, w0, _), (t1, _, _) in zip(log, log[1:]):
            ch0 = w0[0] if isinstance(w0, (list, tuple)) else 0
            on = ch0 and (ch0 > 0) == (sign*forward_sign > 0) and abs(ch0) >= dead
            if on:
                since = t0 if since is None else since
                asked += t1 - t0
                peak = max(peak, abs(ch0))
                if t0 - since >= delay:
                    speeds += [r[4] for r in rows if t0 <= r[0] < t1 and r[4] is not None]
            else:
                since = None
        if asked:
            med = statistics.median(speeds) if speeds else None
            start = (starts or {}).get(name)
            small = bool(start) and peak < 1.5*start
            out[name] = dict(seconds_asked=round(asked, 2), median_cm_s=med, peak_counts=peak,
                             verdict="no reading" if med is None else
                             "moved" if abs(med) >= 3 else
                             "push too small to judge" if small else "did not move")
    return out


def counts(value, full, dead):
    """Thousandths of stick to counts: 0 stays 0, anything else starts at the dead zone."""
    if not value or not full:
        return 0
    size = dead + abs(value)/1000*(full - dead)
    return int(math.copysign(min(full, round(size)), value))


class Gate:
    """ch0 and ch1 for this heartbeat, or zero. Every reason is recorded."""

    def __init__(self, caps, leash=LEASH_M, path=PATH_M):
        self.caps, self.leash, self.path_cap = caps, leash, path
        self.zeroed = {}
        self.travel = 0.              # net signed metres from the start
        self.path = 0.                # total metres driven
        self.out = (0, 0)
        self.last = None

    def integrate(self, dt, speed_cm_s):
        if speed_cm_s is not None and 0 < dt < .5:
            self.travel += speed_cm_s/100*dt
            self.path += abs(speed_cm_s)/100*dt

    def drive(self, now, command, standing_problem=None, speed_cm_s=None):
        """command: (Mac time received, throttle, yaw, deadman, inhibit) or None."""
        reason = None
        if self.caps.practice:
            reason = "practice only"
        elif command is None:
            reason = "no command"
        elif standing_problem:
            reason = "standing stop"
        else:
            at, throttle, yaw, deadman, inhibit = command
            if not 0 <= now - at <= COMMAND_AGE:
                reason = "command late"
            elif inhibit:
                reason = "headset stop"
            elif not deadman:
                reason = "hands released"
            elif speed_cm_s is not None and abs(speed_cm_s) > SPEED_STOP_CM_S:
                reason = "speed"
            elif abs(self.travel) > self.leash:
                reason = "leash"
            elif self.path > self.path_cap:
                reason = "path"
        if reason:
            self.zeroed[reason] = self.zeroed.get(reason, 0) + 1
            self.out, self.last = (0, 0), now
            return 0, 0, reason
        _, throttle, yaw, _, _ = command
        c = self.caps
        if throttle and (1 if throttle > 0 else -1) not in c.sticks:
            throttle = 0                  # a direction DRIVE did not verify
        want = (c.forward_sign*counts(throttle, c.ch0_max, c.ch0_dead), c.ch1(yaw))
        dt = .02 if self.last is None else max(0., min(.05, now - self.last))
        self.last = now
        out = []
        for w, o, cap in zip(want, self.out, (c.ch0_max, c.ch1_max)):
            if w == 0 or (o and (w > 0) != (o > 0)) or abs(w) <= abs(o):
                out.append(0 if (o and w and (w > 0) != (o > 0)) else w)   # reversals go through 0
            else:
                rise = max(1, round(cap*dt/RISE_S)) if dt else 0
                start = o if o else 0
                out.append(int(math.copysign(min(abs(w), abs(start) + rise), w)))
        self.out = tuple(out)
        return self.out[0], self.out[1], None


def compose(media, ch0, ch1, ch2, k, caps, pan_max):
    """One standing word with these offsets, audited before it may be sent."""
    if (abs(ch0) > caps.ch0_max or abs(ch1) > caps.ch1_max or abs(ch2) > pan_max
            or not -CENTRE <= k <= CENTRE):
        raise Stop("Unexpected headdrive request")
    word = media.RcHeartbeat(ch0=1000+ch0, ch1=1000+ch1, ch2=1000+ch2, ch3=CENTRE+k, nav_flag=1).pack()
    expected = ((1000+ch0) | (1000+ch1) << 11 | (1000+ch2) << 22 | (CENTRE+k) << 33 | 31 << 39
                | 16 << 45 | 1 << 56)
    if word != expected.to_bytes(8, "little"):
        raise Stop("Unexpected headdrive format")
    hb = media.RcHeartbeat.unpack(word)
    if (hb.ch0, hb.ch1, hb.ch2, hb.ch3) != (1000+ch0, 1000+ch1, 1000+ch2, CENTRE+k) or any(
            (hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd, hb.jump_mode,
             hb.third_person_mode, hb.no_liveview, hb.max_speed)) or hb.roll != 31 or hb.height != 16:
        raise Stop("Unexpected headdrive format")
    return word


# ---- the live run ---------------------------------------------------------------------------
import ipaddress  # noqa: E402
import os  # noqa: E402
import select  # noqa: E402
import socket  # noqa: E402
import statistics  # noqa: E402
import sys  # noqa: E402

from . import standing_turn as st, wire  # noqa: E402
from .h265 import is_keyframe  # noqa: E402
from .safety import SafetyConfig, SafetyController  # noqa: E402
from .standing_nod import PERIOD  # noqa: E402

HEADSET_PORT = 47800
DRIVE_SECONDS = 15*60.
BLIND_DRIVE = .3              # seconds without a good picture match: no drive
SEND_BUFFER = 4*1024*1024     # as Codex's server: a 151 KB keyframe is 127 datagrams at once
STATUS_PERIOD = .05           # BecomeBeni wants a status echo younger than 0.22 s
KEY_EVERY = .25               # s between key-picture requests the headset asked for


class Words:
    """frames for the link: keys (k, ch0, ch1, ch2), or a plain k. Each word audited once."""

    def __init__(self, media, caps, pan_max=0):
        self.media, self.caps, self.pan_max = media, caps, pan_max
        self.cache = {}

    def _key(self, key):
        return (key, 0, 0, 0) if isinstance(key, int) else tuple(key)

    def __getitem__(self, key):
        key = self._key(key)
        if key not in self.cache:
            k, ch0, ch1, ch2 = key
            self.cache[key] = compose(self.media, ch0, ch1, ch2, k, self.caps, self.pan_max)
        return self.cache[key]

    def get(self, key, default=None):
        try:
            return self[key]
        except Stop:
            return default


class HeadDrive(st.Turn):
    """The standing level hold of TURN (camera on, keep-alive, every standing stop) with the
    wheels from the headset's Tank requests during "drive". Head look is ignored (plain)."""

    def __init__(self, caps, leash=LEASH_M):
        super().__init__(2, (20,), shape="TURN")
        self.plan = [("camera on", st.NEUTRAL, st.CAMERA_WAIT), ("drive", st.NEUTRAL, DRIVE_SECONDS),
                     ("end", st.NEUTRAL, st.END), ("camera off", st.NEUTRAL, st.OFF)]
        self.offsets = {}
        self.extension = set()
        self.caps = caps
        self.gate_ = Gate(caps, leash)
        self.command = None           # (Mac time, throttle, yaw, deadman, inhibit) from the headset
        self.wheels = (0, 0)
        self.reasons = []
        self.last_rows = 0
        self.speeds = []

    def _travel(self, watch):
        rows = watch.rows
        for i in range(max(1, self.last_rows), len(rows)):
            t0, t1, v0, v1 = rows[i-1][0], rows[i][0], rows[i-1][4], rows[i][4]
            if self.phase == "drive" and v0 is not None and v1 is not None:
                self.gate_.integrate(t1 - t0, (v0 + v1)/2)
            if v1 is not None:
                self.speeds.append(v1)
        self.last_rows = len(rows)

    def tick(self, now, watch):
        super().tick(now, watch)
        if self.phase in ("check", "settle", "done"):
            return
        self._travel(watch)
        speed = next((r[4] for r in reversed(watch.rows) if r[4] is not None), None)
        if speed is not None and abs(speed) > SPEED_STOP_CM_S:
            self.stop(now, f"Speed {speed:+.0f} cm/s, beyond 1.0 m/s")
        elif abs(self.gate_.travel) > self.gate_.leash:
            self.stop(now, f"Leash: {self.gate_.travel:+.2f} m from the start")
        elif self.gate_.path > self.gate_.path_cap:
            self.stop(now, f"Path cap: {self.gate_.path:.1f} m driven")

    def request(self, now):
        k = super().request(now)
        if k is None:
            return None
        if isinstance(k, tuple):
            k = k[0]
        ch0 = ch1 = 0
        if self.phase == "drive" and k in (st.NEUTRAL, st.NEUTRAL-1) and not self.reason:
            problem = None if not self.yaw.blind(now) else "picture lost"
            speed = self.speeds[-1] if self.speeds else None
            ch0, ch1, why = self.gate_.drive(now, self.command, problem, speed)
            if why and (not self.reasons or self.reasons[-1][1] != why):
                self.reasons.append((now, why))
        self.wheels = (ch0, ch1)
        return (k, ch0, ch1, 0)


class Pictures:
    """Codex's ResilientPreview path in a thread: decode every Beni unit, encode the newest
    picture as a standalone HEVC keyframe at 24 a second, never one older than 180 ms.

    BecomeBeni's receiver decodes one picture at a time and, after any picture it could not take,
    waits for a keyframe. Beni's own stream (60 a second, a keyframe each second) left it waiting
    nearly all the time at 21:28 (1550 of 1642 controls asked for a keyframe), so its picture went
    stale and the view closed. Codex's server sends only standalone keyframes; so does this.
    """

    def __init__(self, rate=None, max_age_us=None, encoder=None, decoder=None):
        import queue
        import threading
        from .robot_link import resilient
        self.rate = rate or resilient.RATE
        self.max_age_us = max_age_us or resilient.MAX_AGE_US
        self.units = queue.Queue(maxsize=240)        # 4 s of Beni's units at most
        self.out = queue.Queue(maxsize=4)
        self.counts = dict(units=0, decoded=0, encoded=0, too_old=0, decode_errors=0,
                           encode_errors=0, units_dropped=0)
        self.size = (0, 0)
        self._encoder, self._decoder = encoder, decoder
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="headdrive-pictures", daemon=True)
        self._thread.start()

    def feed(self, unit, rx_us):
        try:
            self.units.put_nowait((unit, rx_us))
            self.counts["units"] += 1
        except Exception:
            self.counts["units_dropped"] += 1

    def ready(self):
        """Encoded pictures waiting to be sent: [(data, rx_us)]."""
        got = []
        while True:
            try:
                got.append(self.out.get_nowait())
            except Exception:
                return got

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.)

    def _run(self):
        import queue
        try:
            if self._decoder is None:
                import av
                self._decoder = av.CodecContext.create("hevc", "r")
                self._decoder.thread_count = 1
                decode = lambda data: self._decoder.decode(av.Packet(data))   # noqa: E731
            else:
                decode = self._decoder
            if self._encoder is None:
                from .robot_link.resilient import PictureEncoder
                self._encoder = PictureEncoder()
        except Exception:
            self.counts["decode_errors"] += 1
            return
        latest, next_at = None, 0.
        while not self._stop.is_set():
            try:
                unit, rx = self.units.get(timeout=.01)
                try:
                    for frame in decode(unit):
                        latest = (frame, rx)
                        self.counts["decoded"] += 1
                except Exception:
                    self.counts["decode_errors"] += 1
                if not self.units.empty():
                    continue                         # decode everything queued before encoding
            except queue.Empty:
                pass
            now = time.monotonic()
            if latest is None or now < next_at:
                continue
            frame, rx = latest
            latest = None
            if time.time_ns()//1000 - rx >= self.max_age_us:
                self.counts["too_old"] += 1
                continue
            try:
                picture = self._encoder.encode(frame, rx)
            except Exception:
                self.counts["encode_errors"] += 1
                continue
            if time.time_ns()//1000 - rx >= self.max_age_us:
                self.counts["too_old"] += 1
                continue
            next_at = max(next_at + 1/self.rate, now + .75/self.rate)
            self.size = (picture.width or 0, picture.height or 0)
            self.counts["encoded"] += 1
            try:
                self.out.put_nowait((picture.data, picture.bridge_rx_us or rx))
            except queue.Full:
                pass


class Headset:
    """Protocol v1 from BecomeBeni: one headset on Beni's network, claimed on a neutral packet."""

    def __init__(self, sock, safety, own, network=None):
        self.sock, self.safety, self.own = sock, safety, own
        self.network = network        # None: Beni's Wi-Fi; REPLAY: any private address
        self.peer = None
        self.seen = 0.
        self.offset = None
        self.frame_no = 0
        self.key_sent = False
        self.counts = dict(controls=0, bad=0, refused=0, fragments=0, frames=0, frames_cut=0,
                           key_requests=0, keys_asked=0)
        self.pose_gate = False
        self.key_wanted = False

    def receive(self, data, peer, now):
        try:
            ip = ipaddress.IPv4Address(peer[0])
        except ValueError:
            return None
        if self.network == "private":
            if not ip.is_private or peer[0] == self.own:
                return None
        elif ip not in st.pilot.HOTSPOT_NETWORK or not 2 <= ip.packed[-1] <= 254 or peer[0] == self.own:
            return None
        try:
            if wire.packet_type(data) != wire.TYPE_CONTROL:
                return None
            pkt = wire.Control.decode(data, strict=True)
        except wire.WireError:
            self.counts["bad"] += 1
            if peer == self.peer:
                self.safety.require_neutral_release()
            return None
        if self.peer != peer:
            if self.peer is not None and now - self.seen < 2.:
                return None
            if pkt.deadman or pkt.armed or pkt.action_code or pkt.throttle or pkt.yaw:
                self.counts["refused"] += 1
                return None
            self.peer, self.offset, self.key_sent = peer, None, False
            self.key_wanted = True
            self.safety.reset_client()
            print(f"  Headset connected from {peer[0]}.", flush=True)
        if not self.safety.accepts_sequence(pkt.seq):
            return None
        off = now - pkt.t_send_us/1e6
        if self.offset is not None and (pkt.t_send_us <= self.safety.last_t_send_us
                                        or abs(off - self.offset) >= self.safety.cfg.watchdog_s):
            self.safety.require_neutral_release()
            return None
        if self.offset is None or off < self.offset:
            self.offset = off
        self.seen = now
        self.counts["controls"] += 1
        self.pose_gate = bool(pkt.flags & wire.FLAG_POSE_GATE)
        if pkt.flags & wire.FLAG_REQUEST_KEYFRAME:
            self.counts["key_requests"] += 1
            self.key_wanted = True
        self.safety.on_control(pkt, now, True, action_allowed=False, transit_age_s=off - self.offset)
        return pkt

    def command(self, now, drive_ready):
        """(time, throttle, yaw, deadman, inhibit) after Codex's SafetyController, or None."""
        if self.peer is None or self.safety._last is None:
            return None
        out = self.safety.output(now, drive_ready)
        pkt = self.safety._last
        held = pkt.deadman and self.pose_gate and self.safety.state == wire.SAFETY_DRIVING
        return (self.safety._last_control_at or 0., out.throttle, out.yaw, held,
                out.inhibited or bool(pkt.flags & wire.FLAG_INHIBIT_HEAD))

    def status(self, now, drive_ready, size):
        if self.peer is None:
            return
        s = self.safety
        try:
            self.sock.sendto(wire.Status(
                last_seq=s.last_seq, echo_t_send_us=s.last_t_send_us, bridge_time_us=int(time.time()*1e6),
                link_state=wire.LINK_READY if drive_ready else wire.LINK_PREVIEW, safety_state=s.state,
                last_action_id=s.last_action_id, last_action_result=s.last_action_result,
                speed_cap_pct=100 if drive_ready else 0, video_width=size[0], video_height=size[1],
                flash_us=0).encode(), self.peer)
        except OSError:
            pass

    def video(self, unit, arrived, rx_us=None):
        if self.peer is None:
            return
        key = is_keyframe(unit)
        if not self.key_sent and not key:
            return
        self.key_sent = True
        self.frame_no = (self.frame_no + 1) & 0xFFFFFFFF
        rx = rx_us if rx_us is not None else int(time.time()*1e6)
        for frag in wire.fragment_frame(self.frame_no, unit, key, rx):
            try:
                self.sock.sendto(frag.encode(), self.peer)
                self.counts["fragments"] += 1
            except OSError:
                # A cut frame cannot be decoded and nor can anything after it until the next
                # keyframe: send nothing more until one, and ask Beni for it now.
                self.counts["frames_cut"] += 1
                self.key_sent = False
                self.key_wanted = True
                return
        self.counts["frames"] += 1

    def ask_key(self, now, core, last):
        """A key picture when the headset asked (or a frame was cut), at most every KEY_EVERY."""
        if not self.key_wanted or now - last < KEY_EVERY:
            return last
        self.key_wanted = False
        try:
            core.key_picture()
            self.counts["keys_asked"] += 1
        except Exception:
            pass
        return now


class ForwardCamera:
    """standing_video's Camera, and each complete picture also goes to the headset."""

    def __new__(cls, recorder, decoder, more, pictures):
        from .standing_video import Camera

        class Forward(Camera):
            def receive(self, stream, data, flags, arrived):
                if stream != 1 or not data or flags is None:
                    return
                self.segments.append(arrived)
                done = self.units.add(data, flags, arrived)
                if done is None:
                    return
                first, unit = done
                self.pictures.append((arrived, len(unit)))
                try:
                    self.recorder.write(arrived, unit)
                except OSError as exc:
                    self.error(arrived, f"raw recording {type(exc).__name__}")
                self.decoder.feed(arrived, unit)
                pictures.feed(unit, time.time_ns()//1000)
        return Forward(recorder, decoder, more)


def replay(folder, raw=None, seconds=120., clock=time.monotonic):
    """HEADDRIVE REPLAY: no robot. A recorded Beni stream goes to BecomeBeni exactly as HEADDRIVE
    sends it (standalone keyframes, status, the same claim and safety), so the headset's picture
    can be checked on any Wi-Fi. Never drives: link state PREVIEW, nothing is sent to Beni."""
    from .video_measure import read_raw
    paths = sorted(folder.glob("Beni-*.hevcraw"), key=lambda p: p.stat().st_mtime) if raw is None else [raw]
    paths = [p for p in paths if p.stat().st_size > 1_000_000]
    if not paths:
        raise Stop("No recorded Beni stream (.hevcraw) in the reports folder")
    path = paths[-1]
    units = list(read_raw(path))
    if not units:
        raise Stop(f"{path.name} has no pictures")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.connect(("192.168.0.1", 9))
            own = probe.getsockname()[0]
        except OSError:
            own = "0.0.0.0"
    print("Beni   •   HEADDRIVE REPLAY   •   No robot: a recorded Beni picture to BecomeBeni")
    print(f"Recording: {path.name}, {len(units)} pictures, looped.")
    print(f"In BecomeBeni on the Vision Pro (same Wi-Fi as this Mac): Tank, connect to {own},"
          f" port {HEADSET_PORT}, open FPV. It shows Test: nothing drives. Return here ends.")
    safety = SafetyController(SafetyConfig(speed_cap=1., yaw_cap=1.))
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), scope="headdrive replay, no robot",
                  recording=path.name)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as head:
        head.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SEND_BUFFER)
        head.bind(("0.0.0.0", HEADSET_PORT))
        head.setblocking(False)
        headset = Headset(head, safety, own, network="private")
        pictures = Pictures()
        start = clock()
        t0 = units[0][0]
        span = units[-1][0] - t0 + 1/60
        i, loops, next_status = 0, 0, 0.
        try:
            while clock() - start < seconds:
                ready, _, _ = select.select([head, sys.stdin], [], [], .003)
                now = clock()
                if sys.stdin in ready:
                    sys.stdin.readline()
                    break
                if head in ready:
                    try:
                        data, peer = head.recvfrom(2048)
                        headset.receive(data, peer, now)
                    except BlockingIOError:
                        pass
                while (units[i][0] - t0) + loops*span <= now - start:
                    pictures.feed(units[i][1], time.time_ns()//1000)
                    i += 1
                    if i == len(units):
                        i, loops = 0, loops + 1
                headset.command(now, False)
                for data, rx in pictures.ready():
                    headset.video(data, now, rx)
                if now >= next_status:
                    next_status = now + STATUS_PERIOD
                    headset.status(now, False, pictures.size)
        finally:
            pictures.close()
            report.update(headset=headset.counts, pictures=dict(pictures.counts, size=list(pictures.size)))
            out = folder / f"Beni-headdrive-replay-{time.strftime('%Y%m%d-%H%M%S')}.json"
            with open(out, "x", opener=lambda n, f: os.open(n, f, 0o600)) as fh:
                json.dump(report, fh, default=str)
            c = headset.counts
            print(f"Pictures sent {c['frames']}, controls {c['controls']}, keyframe requests"
                  f" {c['key_requests']}. Saved {out.name}.")
    return report


def run(folder, answer="HEADDRIVE"):
    from . import paired, paired_runtime, pilot, video_measure as vm
    from .standing_nod import Watch, analyse
    from .standing_video import VideoLink, spacing
    words_ = answer.strip().upper().split()
    if not words_ or words_[0] != "HEADDRIVE":
        raise Stop("Cancelled")
    if words_[1:] == ["REPLAY"]:
        return replay(folder)
    leash = LEASH_M
    for w in words_[1:]:
        if w.startswith("LEASH="):
            try:
                leash = float(w[6:])
            except ValueError:
                raise Stop("LEASH must be metres") from None
            if not .5 <= leash <= 5:
                raise Stop("LEASH must be 0.5 to 5 metres")
        elif w in ("TILT", "LOOK"):
            raise Stop(f"HEADDRIVE {w} is not built yet: type HEADDRIVE for driving only")
        else:
            raise Stop(f"Unknown HEADDRIVE option {w}")
    caps = load_caps(folder)
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   Drive with your hands in BecomeBeni (Tank)   •   Supervised test")
    print()
    print(caps.why)
    if caps.practice:
        print("PRACTICE ONLY: the picture is live but Beni's wheels get no request. BecomeBeni shows Test.")
    elif caps.turn_only:
        print(f"Turning on the spot only, top turn about {caps.top_deg_s:.0f} deg/s. Forward/back stay at 0.")
    else:
        print(f"Top speed about {caps.top_cm_s:.0f} cm/s, top turn about {caps.top_deg_s:.0f} deg/s.")
        print(f"Leash: {leash:.1f} m from where Beni starts; total path {PATH_M:.0f} m. Then Beni stops.")
        print(f"Faster than 1 m/s on any reading stops. Three readings above"
              f" {caps.top_cm_s + TRAVELLING_EXTRA:.0f} cm/s stop (the usual 30 cm/s rule is raised for this).")
    print("Head movement does nothing to Beni in this run; Beni keeps its head level.")
    print("Three ways to stop: let go of either pinch, press Stop in BecomeBeni, or Return here.")
    print("Clear floor, 2.5 m free all round, nobody near the wheels. Pilot closed, phone in hand.")
    print("In BecomeBeni on the Vision Pro: Tank, connect to this Mac (port 47800) and open FPV.")
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    print(f"In BecomeBeni, connect to this Mac at {source}, port {HEADSET_PORT}.")
    runtime = paired_runtime.load()
    words = Words(runtime[1], caps)
    words[(st.NEUTRAL, caps.ch0_max, caps.ch1_max, 0)]       # audit the extremes before anything
    words[(st.NEUTRAL, -caps.ch0_max, -caps.ch1_max, 0)]
    identity = paired.load_pair(pilot.PROFILE)
    watch, trial = Watch(), HeadDrive(caps, leash)
    watch.travel_stop = False         # the leash replaces the 0.30 m marks stop
    watch.speed_limit = caps.top_cm_s + TRAVELLING_EXTRA if caps.ch0_max else watch.speed_limit
    safety = SafetyController(SafetyConfig(speed_cap=1., yaw_cap=1.))
    stamp = time.strftime("%Y%m%d-%H%M%S")
    prefix = f"Beni-headdrive-{stamp}"
    recorder = vm.RawRecorder(folder / f"{prefix}.hevcraw")
    decoder = vm.LiveDecoder(folder / f"{prefix}-decoder.log", on_shift=trial.yaw.add)
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), scope="headset tank drive, standing",
                  caps=caps.__dict__ | dict(top_cm_s=caps.top_cm_s, top_deg_s=caps.top_deg_s),
                  leash_m=leash, path_m=PATH_M, practice=caps.practice, complete=False)
    log = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as head:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            head.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SEND_BUFFER)
            head.bind(("0.0.0.0", HEADSET_PORT))
            head.setblocking(False)
            report["send_buffer"] = head.getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF)
            headset = Headset(head, safety, source)

            pictures = Pictures()
            report["_pictures"] = pictures
            camera = ForwardCamera(recorder, decoder, runtime[1].F_MORE, pictures)
            link = VideoLink(robot.send, identity, watch, *runtime, camera)
            link.frames = words
            report["_link"] = link
            next_status = 0.
            key_at = -1.
            try:
                while trial.phase != "done":
                    ready, _, _ = select.select([robot, head, sys.stdin], [], [], .003)
                    now = time.monotonic()
                    if sys.stdin in ready:
                        sys.stdin.readline()
                        if trial.phase == "check":
                            raise Stop("Stopped in Terminal")
                        trial.stop(now, "Stopped in Terminal")
                    if head in ready:
                        try:
                            data, peer = head.recvfrom(2048)
                            headset.receive(data, peer, now)
                        except BlockingIOError:
                            pass
                    if robot in ready:
                        link.receive(robot.recv(65535), now)
                    drive_ready = not caps.practice and trial.phase == "drive" and not trial.reason
                    trial.command = headset.command(now, drive_ready)
                    camera.poll()
                    for data, rx in pictures.ready():
                        headset.video(data, now, rx)
                    link.update(trial, time.monotonic())
                    if link.log and (not log or log[-1][0] != link.log[-1][0]):
                        log.append((link.log[-1][0], trial.wheels, trial.command[1:3] if trial.command else None))
                    if link.ready:
                        key_at = headset.ask_key(now, link.core, key_at)
                    if now >= next_status:
                        next_status = now + STATUS_PERIOD
                        headset.status(now, drive_ready, pictures.size)
                report["result"] = trial.reason or "ended"
            finally:
                try:
                    link.close()
                finally:
                    report.pop("_link", None)
                    report["sent_words"] = sum(link.sent.values())
                    pics = report.pop("_pictures", None)
                    if pics is not None:
                        pics.close()
                        report["pictures"] = dict(pics.counts, size=list(pics.size), rate=pics.rate)
    except (KeyboardInterrupt, Exception) as exc:
        report.setdefault("result", str(exc) if isinstance(exc, Stop) else type(exc).__name__)
        raise
    finally:
        recorder.close()
        decoder.close()
        report["events_ms"] = trial.events
        try:
            report.update(analyse(watch, trial, False))
        except Exception as exc:
            report["analyse_error"] = type(exc).__name__
        origin = trial.began or 0.
        report["zeroed"] = trial.gate_.zeroed
        report["zero_reasons_ms"] = [[round((t-origin)*1000), w] for t, w in trial.reasons[:2000]]
        report["travel_m"] = round(trial.gate_.travel, 3)
        report["path_m_driven"] = round(trial.gate_.path, 3)
        report["wheels_ms"] = [[round((t-origin)*1000), w, c] for t, w, c in log[::5][:20000]]
        report["heartbeats"] = spacing([t for t, *_ in log]) if log else None
        try:
            report["drive_response"] = drive_response(log, watch.rows, caps.ch0_dead or 1, caps.forward_sign)
        except Exception as exc:
            report["drive_response"] = dict(error=type(exc).__name__)
        speeds = [abs(v) for v in trial.speeds]
        report["speed_cm_s"] = dict(max=max(speeds), median=statistics.median(speeds)) if speeds else None
        try:
            report["headset"] = headset.counts
        except NameError:
            pass
        path = folder / f"{prefix}.json"
        with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
            json.dump(report, out, allow_nan=False, default=str)
        print()
        print("Result:", report.get("result"), f" Travel {report['travel_m']:+.2f} m,"
              f" path {report['path_m_driven']:.2f} m. Drive zeroed: {trial.gate_.zeroed}.")
        print(f"Saved {path.name}.")
