"""DRIVE: the Mac's forward and back on a standing Beni, in pulses on ch0.

Before the
headset drives, the Mac measures what ch0 does: TURN's skeleton (level, the picture, every
standing stop) with ch0 pulses instead of a turn channel:

    5 s level
    for each size a = 40, 80, 120, 160, 240, 320 counts: +a 1.0 s, centre 2.5 s, -a 1.0 s, centre 2.5 s
    3 s level, then the usual gentle end.

1.0 s pulses (the 20:49 run's 0.4 s were shorter than Beni's 0.5 s drive delay) reach a steady
speed, the median of each pulse's last 0.4 s; the fit of those is what HEADDRIVE drives with.
Every word is the audited standing word with ch0 at centre or one planned offset; ch1 and ch2
are 1000 in every word. max_speed is 0. Owner's decision, 21:11: for this word only, its own
travel accounting replaces the standing 0.30 m marks stop and the three readings at 30 cm/s become
three at 60 cm/s; it stops if one pulse moves more than 0.50 m, the net more than 0.60 m from the
start, any speed reading above 0.8 m/s, or Beni turns more than 15 degrees (the picture, else
Beni's gimbal angle). A lost picture measurement is noted, not a stop. Each pulse goes only if
every earlier one moved under 0.45 m and 0.5 m/s and the speed 1.5 s after centring was back
within the base's rocking noise plus 5 cm/s, and never a size the fit predicts beyond 45 cm/s.
Every other standing stop is unchanged. Writes drive-calibration.json.
"""
from __future__ import annotations

import json
import os
import statistics
import time

from . import standing_turn as st
from .standing_turn import NEUTRAL, Stop

SIZES = (40, 80, 120, 160, 240, 320)
PULSE, REST = 1., 2.5         # 1 s: longer than Beni's 0.5 s drive delay, so it reaches steady speed
PULSE_MOVE, NET_MOVE, SPEED_STOP, YAW_STOP = .50, .60, 80., 15.
GATE_MOVE, GATE_SPEED, RESIDUAL_AT, RESIDUAL_EXTRA = .45, 50., 1.5, 5.
PREDICT_MAX = 45.             # cm/s steady: a size the fit predicts beyond this is not sent
STEADY_S = .4                 # the last part of a pulse whose median speed is its steady speed
TRAVELLING_CM_S = 60.         # DRIVE only: three readings above this replace the standing 30 cm/s
MOVED_CM_S = 3.               # a pulse whose speed reached this beyond the noise moved Beni
STEADY_MOVED = .75            # of the base's rocking noise: a steady speed this large is real motion
FORWARD_TRY = 240             # forward that has not moved by this size: the run ends, backward only
DRIVE_CALIBRATION = "drive-calibration.json"


st.SHAPES["DRIVE"] = st.Shape("DRIVE", SIZES, PULSE, REST, None, RESIDUAL_AT, YAW_STOP, YAW_STOP,
                              None, RESIDUAL_AT)


class Drive(st.Turn):
    """TURN's level, stops and gentle end, with timed pulses on ch0 and its own travel stops."""

    def __init__(self, sizes=None):
        super().__init__(2, sizes, shape="DRIVE")
        # Backward first at each size (21:25: +ch0 never moved in two runs while -ch0 did, and net
        # travel ran away backwards). Once backward moves and forward has not, later backward pulses
        # are skipped (sent as rest), so only forward keeps growing until it moves or FORWARD_TRY.
        head, tail = self.plan[:2], self.plan[-2:]
        self.plan = head + [step for a in self.sizes for sign in "-+" for step in (
            (f"{sign}{a}", st.NEUTRAL, self.pulse), (f"rest {sign}{a}", st.NEUTRAL, self.rest))] + tail
        self.skipped = []
        self.channel = 0
        self.allowed = self.sizes
        self.noise = None             # largest |speed| reading in the base, cm/s
        self.origin_s = 0.            # displacement integrated from the base start, metres
        self.last_row = None
        # DRIVE's own stops; FORWARD 2 widens them for its longer pushes.
        self.speed_stop, self.yaw_stop, self.net_move, self.pulse_move = SPEED_STOP, YAW_STOP, NET_MOVE, PULSE_MOVE
        self.speed_limit = TRAVELLING_CM_S

    # ---- travel from the signed speed -------------------------------------------------------
    def _integrate(self, watch):
        rows = watch.rows
        if not rows:
            return
        if self.last_row is None:
            self.last_row = len(rows) - 1
            return
        for i in range(self.last_row + 1, len(rows)):
            t0, t1 = rows[i-1][0], rows[i][0]
            v0, v1 = rows[i-1][4], rows[i][4]
            if v0 is not None and v1 is not None and 0 < t1 - t0 < .5:
                step = (v0 + v1)/2/100*(t1 - t0)
                self.origin_s += step
                if self.current is not None:
                    self.current.moved += step
        self.last_row = len(rows) - 1

    def speed(self, watch):
        for r in reversed(watch.rows):
            if r[4] is not None:
                return r[4]
        return None

    def heading(self, watch):
        """Turn since the base from Beni's own gimbal angle, when the picture cannot say."""
        rows = [r for r in watch.rows if r[7] is not None]
        base = next((r for r in rows if self.base_start is not None and r[0] >= self.base_start), None)
        if base is None or not rows:
            return 0.
        return st.wrap(rows[-1][7] - base[7])/10

    def turned(self, now, watch):
        return self.yaw.value if not self.yaw.blind(now) else self.heading(watch)

    def pulse_moved(self, p):
        v = getattr(p, "steady", None)
        return v is not None and abs(v) >= moving_floor(self.noise)

    def offset(self, now=None):
        if self.phase not in ("check", "settle", "done") and self.plan[self.index][0] in self.skipped:
            return 0
        return super().offset(now)

    def _skip(self, name):
        if not name.startswith("-"):
            return False
        back = [p for p in self.pulses if p.offset < 0 and self.pulse_moved(p)]
        ahead = [p for p in self.pulses if p.offset > 0]
        return bool(back and ahead and not any(self.pulse_moved(p) for p in ahead))

    def steady_points(self):
        """(offset, steady cm/s) of each pulse that moved Beni."""
        out = []
        for p in self.pulses:
            v = getattr(p, "steady", None)
            if v is not None and abs(v) >= (self.noise or 0.) + MOVED_CM_S:
                out.append((p.offset, v))
        return out

    def predicted(self, size):
        pts = [(abs(o), abs(v)) for o, v in self.steady_points()]
        if len(pts) < 2:
            return None
        try:
            line = statistics.linear_regression([a for a, _ in pts], [v for _, v in pts])
        except statistics.StatisticsError:
            return None
        return line.slope*size + line.intercept

    def gate(self, now):
        name = self.plan[self.index][0]
        ahead = [p for p in self.pulses if p.offset > 0]
        if ahead and max(p.offset for p in ahead) >= FORWARD_TRY and not any(self.pulse_moved(p) for p in ahead):
            return f"forward (+ch0) did not move up to {FORWARD_TRY} counts"
        guess = self.predicted(abs(self.offsets.get(name, 0)))
        if guess is not None and guess > PREDICT_MAX:
            return f"{name} predicted {guess:.0f} cm/s"
        for p in self.pulses:
            if abs(p.peak_move) >= GATE_MOVE:
                return f"pulse {p.name} moved {p.peak_move:+.2f} m"
            if abs(p.peak_speed) >= GATE_SPEED:
                return f"pulse {p.name} reached {p.peak_speed:+.0f} cm/s"
            if p.residual is None or abs(p.residual) > (self.noise or 0.) + RESIDUAL_EXTRA:
                return f"Beni still moving {RESIDUAL_AT} s after pulse {p.name}"
        return None

    def _entered(self, now, watch):
        if self.phase in self.offsets and self.phase not in self.skipped and self._skip(self.phase):
            self.skipped.append(self.phase)
            self.note(now, f"skipped {self.phase}: backward moves, forward has not yet")
            return
        if self.phase in self.skipped:
            return
        super()._entered(now, watch)
        if self.phase == "base":
            self.origin_s = 0.
            self.last_row = None
            self.watch.travel_stop = False        # replaced by this test's own travel accounting
            self.watch.speed_limit = self.speed_limit
        if self.base_end is not None and self.noise is None:
            speeds = [abs(r[4]) for r in watch.rows if r[4] is not None
                      and self.base_start <= r[0] <= self.base_end]
            self.noise = max(speeds) if speeds else 0.
        p = self.current
        if p is not None and not hasattr(p, "moved"):
            p.moved = p.peak_move = p.peak_speed = 0.
            p.residual = p.stop_distance = p.started_moving = p.steady = None
            p.speeds = []
            p.blind = False
            p.origin0 = self.origin_s

    def _check(self, now, watch):
        if self.base_start is None:
            return
        self._integrate(watch)
        yaw = self.yaw
        if self.offset(now) and yaw.blind(now) and self.current is not None:
            self.current.blind = True             # a note: the speed and counters still measure
        v = self.speed(watch)
        if v is not None and abs(v) > self.speed_stop:
            self.stop(now, f"Speed {v:+.0f} cm/s, beyond {self.speed_stop:.0f}")
            return
        turned = self.turned(now, watch)
        if abs(turned) > self.yaw_stop:
            self.stop(now, f"Turned {turned:+.1f} degrees while driving")
            return
        if abs(self.origin_s) > self.net_move:
            self.stop(now, f"Net {self.origin_s:+.2f} m from the start")
            return
        p = self.current
        if p is None:
            return
        if abs(p.moved) > abs(p.peak_move):
            p.peak_move = p.moved
        if v is not None and abs(v) > abs(p.peak_speed):
            p.peak_speed = v
        if v is not None and p.started_moving is None and abs(v) >= (self.noise or 0.) + MOVED_CM_S:
            p.started_moving = now - p.start
        if abs(p.moved) > self.pulse_move:
            self.stop(now, f"One pulse moved {p.moved:+.2f} m")
            return
        if p.centred is not None:
            if p.stop_distance is None and v is not None and abs(v) <= (self.noise or 0.) + MOVED_CM_S \
                    and now - p.centred > .05:
                p.stop_distance = p.moved - getattr(p, "moved_at_centre", p.moved)
            if p.residual is None and now - p.centred >= RESIDUAL_AT:
                p.residual = v
        else:
            if v is not None and now - p.start >= self.pulse_of(p) - STEADY_S:
                p.speeds.append(v)
                p.steady = statistics.median(p.speeds)
            if now - p.start >= self.pulse_of(p) - .01:
                p.moved_at_centre = p.moved


def drive_table(trial, watch):
    out = []
    for p in trial.pulses:
        end = (p.centred or p.start + PULSE) + REST
        rows = [r for r in watch.rows if p.start <= r[0] <= end]
        pics = [s for s in trial.yaw.series if p.start <= s[0] <= end]
        out.append(dict(
            pulse=p.name, offset=p.offset,
            moved_m=round(p.moved, 3), peak_move_m=round(p.peak_move, 3),
            peak_speed_cm_s=p.peak_speed, residual_cm_s=p.residual,
            steady_cm_s=None if getattr(p, "steady", None) is None else round(p.steady, 1),
            picture_lost=bool(getattr(p, "blind", False)),
            delay_ms=round(p.started_moving*1000) if p.started_moving is not None else None,
            stopping_m=round(p.stop_distance, 3) if p.stop_distance is not None else None,
            counters_mm=[round(1000*(b-a)) if a is not None and b is not None else None
                         for a, b in zip(st.odometer_at(watch.rows, p.start), st.odometer_at(watch.rows, end))],
            yaw_deg=round(pics[-1][1] - p.yaw0, 2) if pics else None,
            expand_px=round(pics[-1][3] - p.expand0, 2) if pics else None,
            pitch_deg=st.span([r[5]/10 if r[5] is not None else None for r in rows]),
            roll_deg=st.span([r[6]/10 if r[6] is not None else None for r in rows])))
    return out


def moving_floor(noise):
    return max(MOVED_CM_S, STEADY_MOVED*(noise or 0.))


def calibrate(trial, table, report_name, clock=time.time):
    """Per direction. A pulse moved Beni when its steady speed clears the rocking; forward is the
    direction whose ch0 sign gives a positive speed. Two directions showing the same speed sign
    cannot both be real: the weaker one is rocking (21:25, +ch0 read -5 cm/s while -ch0 read -16)."""
    noise = trial.noise or 0.
    floor = moving_floor(noise)
    by_sign = {s: [r for r in table if (r["offset"] > 0) == (s > 0) and r.get("steady_cm_s") is not None
                   and abs(r["steady_cm_s"]) >= floor] for s in (1, -1)}
    med = {s: statistics.median(r["steady_cm_s"] for r in rows) for s, rows in by_sign.items() if rows}
    if len(med) == 2 and (med[1] > 0) == (med[-1] > 0):
        weak = min(med, key=lambda s: abs(med[s]))
        by_sign[weak], _ = [], med.pop(weak)
    votes = {(1 if v > 0 else -1)*s for s, v in med.items()}
    forward = votes.pop() if len(votes) == 1 else None
    moved = by_sign[1] + by_sign[-1]
    dead = min((abs(r["offset"]) for r in moved), default=None)
    steady = [(abs(r["offset"]), abs(r["steady_cm_s"])) for r in moved if r.get("steady_cm_s")]
    line = None
    if len({a for a, _ in steady}) >= 2:
        try:
            fit = statistics.linear_regression([a for a, _ in steady], [v for _, v in steady])
            if fit.slope > 0:
                line = (fit.slope, -fit.intercept/fit.slope)
        except statistics.StatisticsError:
            line = None
    points = [(r["offset"], r["peak_speed_cm_s"]) for r in moved]
    den = sum(o*o for o, _ in points)
    per = line[0] if line else (sum(o*v for o, v in points)/den if den else None)
    delays = [r["delay_ms"]/1000 for r in moved if r["delay_ms"] is not None]
    stops = [abs(r["stopping_m"]) for r in moved if r["stopping_m"] is not None]
    clean = {}
    for r in moved:
        if abs(r["moved_m"]) < PULSE_MOVE and r["residual_cm_s"] is not None \
                and abs(r["residual_cm_s"]) <= noise + RESIDUAL_EXTRA:
            clean.setdefault(abs(r["offset"]), set()).add(1 if r["offset"] > 0 else -1)
    sized = {s: sorted(a for a, signs in clean.items() if s in signs) for s in (1, -1)}
    good = [s for s in (1, -1) if len(sized[s]) >= 2]
    both = sorted(a for a, signs in clean.items() if signs == {1, -1})
    largest = max(both, default=0) if len(good) == 2 else max(sized[good[0]]) if good else 0
    directions = {}
    for name, stick in (("forward", 1), ("backward", -1)):
        s = None if forward is None else stick*forward
        sent = [r for r in table if s is not None and (r["offset"] > 0) == (s > 0)]
        directions[name] = ("unknown" if forward is None else "moving" if s in good
                            else "moved, not clean twice" if by_sign.get(s) else
                            "not moving" if sent else "not tried")
    if forward is None:
        tried = {("+" if r["offset"] > 0 else "-") for r in table}
        directions = {f"{sign}ch0": "not moving" for sign in sorted(tried)}
    slowest = None
    if per and dead:
        slowest = round(abs(per)*dead, 1)
    return dict(
        usable=bool(good) and forward is not None and per is not None,
        directions=directions, moving_stick=sorted(s*forward for s in good) if forward else [],
        skipped=list(getattr(trial, "skipped", [])),
        pulse_s=PULSE, fit_dead_counts=round(line[1], 1) if line else None,
        largest_clean_offset=largest, slowest_cm_s=slowest,
        complete=bool(trial.complete and not trial.reason and not trial.finished_early),
        forward_sign=forward, cm_s_per_count=round(abs(per), 4) if per else None,
        dead_zone_counts=dead, largest_offset=max((abs(r["offset"]) for r in table), default=0),
        delay_s=round(statistics.median(delays), 3) if delays else None,
        stopping_m=round(max(stops), 3) if stops else None,
        rocking_noise_cm_s=noise, reason=trial.reason, finished_early=trial.finished_early,
        pulses=table, time=clock(), date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), report=report_name)


def run(folder, answer=None):
    import gc
    import socket
    from . import paired, paired_runtime, pilot, video_measure as vm
    from .standing_nod import Watch, analyse
    from .standing_video import Camera, spacing
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   Forward and back from the Mac   •   Supervised test")
    print()
    print("The Mac takes a standing Beni, holds it level, then pushes forward and back on ch0,")
    print("1 s each, backward then forward, 2.5 s still after, getting larger: 4%, 8%, 12%, 16%, 24%, 32%,")
    print("each only if the one before came back clean, never one expected beyond 45 cm/s.")
    print("About 50 seconds. Mac only. Lowest speed setting.")
    print("KEEP 2 M CLEAR IN FRONT AND BEHIND, and one metre each side. Nobody near the wheels.")
    print("OPEN FLOOR AHEAD: move anything you put in front of Beni for TURN 1 at least 2 m away.")
    print("(Twice now forward did nothing while backward moved: Beni may refuse to drive at an object.)")
    print("It stops by itself if one push moves Beni more than 50 cm, it ends up 60 cm from the")
    print("start, goes faster than 0.8 m/s, turns more than 15 degrees, or keeps rolling.")
    print("Return here stops: centre at once, then level, then the Mac lets go.")
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    trial = Drive()
    st.turn_words(runtime[1], 0, trial.allowed, allow_drive=True)
    identity = paired.load_pair(pilot.PROFILE)
    watch = Watch()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    prefix = f"Beni-drive-{stamp}"
    recorder = vm.RawRecorder(folder / f"{prefix}.hevcraw")
    decoder = vm.LiveDecoder(folder / f"{prefix}-decoder.log", on_shift=trial.yaw.add)
    camera = Camera(recorder, decoder, runtime[1].F_MORE)
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope="standing drive pulses", variant="DRIVE", channel="ch0", complete=False,
                  plan=[[n, k, s] for n, k, s in trial.plan], offsets=trial.offsets, max_speed=0,
                  limits=dict(pulse_move_m=PULSE_MOVE, net_move_m=NET_MOVE, speed_stop_cm_s=SPEED_STOP,
                              yaw_stop_deg=YAW_STOP, gate_move_m=GATE_MOVE, gate_speed_cm_s=GATE_SPEED,
                              residual_at_s=RESIDUAL_AT, residual_extra_cm_s=RESIDUAL_EXTRA))
    gc.collect()
    gc.freeze()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            try:
                st.session(robot, identity, runtime, trial, watch, report, camera, channel=0,
                           sizes=trial.allowed)
                report["result"] = trial.reason or "sequence complete"
            except (KeyboardInterrupt, Exception) as exc:
                report["result"] = str(exc) if isinstance(exc, Stop) else type(exc).__name__
                raise
            finally:
                link = report.pop("_link", None)
                report["complete"] = bool(trial.complete and not trial.reason
                                          and report.get("result") == "sequence complete")
                report["events_ms"] = trial.events
                report.update(analyse(watch, trial, False))
                table = drive_table(trial, watch)
                report["pulses"] = table
                if link is not None:
                    report["heartbeats"] = spacing([t for t, _ in link.log])
                recorder.close()
                decoder.close()
                path = folder / f"{prefix}.json"
                cal = calibrate(trial, table, path.name)
                report["drive_calibration"] = cal
                with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                    json.dump(report, out, allow_nan=False, default=str)
                if link is not None and table:
                    st.write_calibration(folder, DRIVE_CALIBRATION, cal)
                print()
                print("Result:", report.get("result"), " Finished early:", trial.finished_early)
                for r in table:
                    print(f"  {r['pulse']:>5} moved {r['moved_m']:+.3f} m  peak {r['peak_speed_cm_s']} cm/s"
                          f"  delay {r['delay_ms']} ms  stopping {r['stopping_m']} m  yaw {r['yaw_deg']}"
                          f"  counters {r['counters_mm']}")
                print(f"Forward sign {cal['forward_sign']}, {cal['cm_s_per_count']} cm/s per count,"
                      f" dead zone {cal['dead_zone_counts']} counts. Base rocking {trial.noise} cm/s.")
                print(f"Saved {path.name}" + (f" and {DRIVE_CALIBRATION}." if link is not None and table else "."))
    finally:
        gc.unfreeze()
        recorder.close()
        decoder.close()
