"""FORWARD 2: what tilt and gear do to Beni's forward drive, and where each direction starts.

20 December 23:52 (FORWARD): forward started only near 240 counts (8-10 cm/s) while backward moved
from about 40; "gear 1" (bits 54-55) did not move at 240. nebi 0.2.0 then named the bits: 54-55 are
a posture trigger (never sent) and 56-57 are the speed gear (Soft 0, Standard 1, Sport 2), which
every standing word so far sent as 1. The aim is top speed and no blocks.

DRIVE's skeleton (level, the picture, every standing stop) with these pushes, each word carrying
the condition's gear in bits 56-57 and nothing in 54-55:

    for gear Standard, Soft, Sport; for tilt ch3 = 31 (stock centre), the level hold, nose down 8
    (ch3 = 23):
        tilt and gear change while still (2.5 s), forward 300 counts for 2.0 s, 2.5 s still,
        then a return push of 200 counts back, held until the measured travel is undone (at most
        4 s), 2.5 s still
    then in Standard at the best tilt: forward 120, 160, 200, 240 counts for 2.0 s, each with its
    return push; and back 20, 40, 60, 80 counts, each returned by 300 forward when it moved.

Generous stops for 1.5 m clear both ways: one push more than 0.9 m, the net more than 1.2 m from
the start, a reading above 1.5 m/s, a turn of more than 25 degrees, or any standing stop. Logs per
condition the delay, the speed at 1 s and 2 s, the roll-back, the pitch, the gear Beni reports, its
avoidance flags and any faults. Verdicts on tilt, gear and avoidance; writes forward.json with
forward_start, back_start, the best tilt and sport_ok, which FPV and CALIBRATE read.
Optional and supervised: never part of the FPV path.
"""
from __future__ import annotations

import json
import os
import statistics
import time

from . import standing_drive as sd, standing_turn as st
from .standing_nod import CENTRE, RAMP, RANGE_DITHER, words
from .standing_turn import NEUTRAL, Stop

FORWARD_RESULT = "forward.json"
GEARS = (1, 0, 2)                    # Standard first, Sport last
GEAR_NAMES = {0: "Soft", 1: "Standard", 2: "Sport"}
TILTS = (0, NEUTRAL, -8)             # ch3 - 31: stock centre, the level hold, nose down 8
TILT_NAMES = {0: "stock centre", NEUTRAL: "level hold", -8: "nose down 8"}
PUSH, PUSH_S, TILT_S, REST_S = 300, 2.0, 2.5, 2.5
RETURN_BACK, RETURN_FORWARD, RETURN_MAX, RETURN_MIN = 200, 300, 4.0, .05
COAST_M = .05                        # a return push ends this far short: Beni coasts the rest
PROBE_FORWARD = (120, 160, 200, 240)
PROBE_BACK = (20, 40, 60, 80)
PULSE_MOVE, NET_MOVE, SPEED_STOP, YAW_STOP, SPEED_LIMIT = .90, 1.20, 150., 25., 150.
NET_GATE = .90                       # a push goes only while the net travel is under this


def info(name):
    """(counts, gear, k, kind) of a step name, kind push / back / forth / tilt; None for the
    standard steps. Names: 'tilt g1 k4', '+300 g1 k4', 'rest +300 g1 k4', '-200 back g1 k4',
    '+300 forth g1 kbest @40'; k None for kbest (the best tilt, known once the conditions ran)."""
    parts = [x for x in name.split() if not x.startswith("@")]
    if parts and parts[0] == "rest":
        parts = parts[1:]
    if not parts or parts[0] in ("camera", "base", "end"):
        return None
    k = None if parts[-1] == "kbest" else int(parts[-1][1:])
    gear = int(parts[-2][1:])
    if parts[0] == "tilt":
        return 0, gear, k, "tilt"
    return int(parts[0]), gear, k, parts[1] if len(parts) == 4 else "push"


def plan_steps(gears=GEARS, tilts=TILTS):
    steps = []
    for gear in gears:
        for k in tilts:
            tag = f"g{gear} k{k}"
            steps += [(f"tilt {tag}", k, TILT_S),
                      (f"+{PUSH} {tag}", k, PUSH_S), (f"rest +{PUSH} {tag}", k, REST_S),
                      (f"-{RETURN_BACK} back {tag}", k, RETURN_MAX),
                      (f"rest -{RETURN_BACK} back {tag}", k, REST_S)]
    steps.append(("tilt g1 kbest", None, TILT_S))
    for a in PROBE_FORWARD:
        steps += [(f"+{a} g1 kbest", None, PUSH_S), (f"rest +{a} g1 kbest", None, REST_S),
                  (f"-{RETURN_BACK} back g1 kbest @{a}", None, RETURN_MAX),
                  (f"rest -{RETURN_BACK} back g1 kbest @{a}", None, REST_S)]
    for a in PROBE_BACK:
        steps += [(f"-{a} g1 kbest", None, PUSH_S), (f"rest -{a} g1 kbest", None, REST_S),
                  (f"+{RETURN_FORWARD} forth g1 kbest @{a}", None, RETURN_MAX),
                  (f"rest +{RETURN_FORWARD} forth g1 kbest @{a}", None, REST_S)]
    return steps


def forward_words(media, gears=GEARS, tilts=TILTS):
    """Audited words keyed (k, (ch0, gear)) for every count from the lowest tilt to the highest
    (the ramps and keep-alives), every planned ch0 and every gear; and the plain Standard standing
    words for the gentle end (k alone). Bits 54-55 are zero in every one."""
    lo, hi = min(tilts) - 1, max(max(tilts), NEUTRAL) + 1
    plain = words(media, max(abs(lo), abs(hi)), 1)
    result = {k: plain[k] for k in range(min(lo, 0), max(hi, 0) + 1)}
    offsets = {0, PUSH, -RETURN_BACK, RETURN_FORWARD, *PROBE_FORWARD, *(-a for a in PROBE_BACK)}
    for gear in gears:
        for k in range(lo, hi + 1):
            for off in sorted(offsets):
                word = media.RcHeartbeat(ch3=CENTRE+k, nav_flag=gear, max_speed=0, ch0=1000+off).pack()
                base = (1000 | 1000 << 11 | 1000 << 22 | (CENTRE+k) << 33 | 31 << 39 | 16 << 45
                        | gear << 56)
                if word != (base + off).to_bytes(8, "little") or (int.from_bytes(word, "little") >> 54) & 3:
                    raise Stop("Unexpected standing forward format")
                hb = media.RcHeartbeat.unpack(word)
                if (hb.ch0 != 1000+off or hb.ch1 != 1000 or hb.ch2 != 1000 or hb.ch3 != CENTRE+k
                        or hb.nav_flag != gear or hb.max_speed != 0
                        or any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                                hb.jump_mode, hb.third_person_mode, hb.no_liveview))):
                    raise Stop("Unexpected standing forward format")
                result[(k, (off, gear))] = word
    return result


class Forward(sd.Drive):
    """DRIVE's stops, widened for 1.5 m clear both ways, with a gear and a tilt per condition."""

    def __init__(self, gears=GEARS, tilts=TILTS):
        super().__init__()
        self.gears, self.tilts = tuple(gears), tuple(tilts)
        head, tail = self.plan[:2], self.plan[-2:]
        self.plan = head + plan_steps(self.gears, self.tilts) + tail
        self.offsets = {n: info(n)[0] for n, _, _ in self.plan if n[0] in "+-"}
        self.allowed = sorted({abs(v) for v in self.offsets.values()})
        self.speed_stop, self.yaw_stop, self.net_move, self.pulse_move = SPEED_STOP, YAW_STOP, NET_MOVE, PULSE_MOVE
        self.speed_limit = SPEED_LIMIT
        self.best_k = None
        self.k = 0
        self.moved_at = None
        self.dither = False
        self.toggles = 0
        self.target = None            # the travel a return push undoes back to
        self.returns = []             # [step, metres to undo, metres left, seconds] per return push
        self.rows_seen = 0

    def gear_k(self):
        """(gear, tilt k) for this step: Standard and level outside the conditions."""
        if self.phase in ("check", "settle", "done"):
            return 1, 0
        found = info(self.plan[self.index][0])
        if found is None:
            return 1, NEUTRAL
        _, gear, k, _ = found
        return gear, (k if k is not None else self.best_k if self.best_k is not None else NEUTRAL)

    def pulse_of(self, p):
        return PUSH_S if info(p.name)[3] == "push" else RETURN_MAX

    def _skip(self, name):
        return False

    def gate(self, now):
        if abs(self.origin_s) > NET_GATE:
            return f"net {self.origin_s:+.2f} m from the start before {self.plan[self.index][0]}"
        return None

    # ---- the words ---------------------------------------------------------------------------
    def request(self, now):
        if self.phase in ("check", "done"):
            return None
        if self.phase == "settle":
            if self.k and (self.moved_at is None or now - self.moved_at >= RAMP):
                self.k += -1 if self.k > 0 else 1
                self.moved_at = now
            return self.k
        gear, base = self.gear_k()
        toward = -1 if base > 0 else 1
        if self.k not in (base, base + toward):      # tilt changes one count per RAMP, no push
            if self.moved_at is None or now - self.moved_at >= RAMP:
                self.k += 1 if base > self.k else -1
                self.moved_at = now
                self.dither = False
            return (self.k, (0, gear))
        if self.moved_at is None:
            self.moved_at = now
        elif now - self.moved_at >= RANGE_DITHER:     # the follow's one-count keep-alive
            self.dither = not self.dither
            self.toggles += 1
            self.k, self.moved_at = base + (toward if self.dither else 0), now
        return (self.k, (self.offset(now), gear))

    # ---- steps -------------------------------------------------------------------------------
    def _entered(self, now, watch):
        name = self.phase
        found = info(name) if name not in ("check", "settle", "done") else None
        if found is not None and found[3] == "tilt" and found[2] is None and self.best_k is None:
            self.best_k = best_tilt(self)
            self.note(now, f"best tilt k{self.best_k} ({TILT_NAMES.get(self.best_k, '')})")
        if found is not None and found[3] == "push" and name[0] in "+-":
            self.target = self.origin_s                 # the return push undoes this push
        if found is not None and found[3] in ("back", "forth") and name[0] in "+-":
            undo = self.origin_s - (self.target if self.target is not None else self.origin_s)
            going = -1 if found[3] == "back" else 1
            if undo*going >= -RETURN_MIN:              # nothing, or nothing that way, to undo
                self._shorten(now)
                self.current = None                    # its rest must not re-centre the last push
                self.note(now, f"no return push needed after {undo:+.2f} m")
                return
        super()._entered(now, watch)

    def offset(self, now=None):
        if self.phase in ("check", "settle", "done"):
            return 0
        name = self.plan[self.index][0]
        return self.offsets.get(name, 0) if self.current is not None and self.current.name == name else 0

    def _shorten(self, now):
        name, k, _ = self.plan[self.index]
        self.plan[self.index] = (name, k, max(.02, now - self.started))

    def _check(self, now, watch):
        super()._check(now, watch)
        if self.phase in ("check", "settle", "done") or self.base_start is None:
            return
        name = self.plan[self.index][0]
        found = info(name)
        p = self.current
        if p is not None and len(watch.rows) != self.rows_seen and watch.rows:
            self.rows_seen = len(watch.rows)
            r = watch.rows[-1]
            if not hasattr(p, "trace"):
                p.trace = []
            p.trace.append((round(now - p.start, 3), round(p.moved, 4), r[4], r[5]))
        if (found is not None and found[3] in ("back", "forth") and name[0] in "+-"
                and p is not None and p.name == name and p.centred is None and self.target is not None):
            left = self.origin_s - self.target
            going = -1 if found[3] == "back" else 1
            if left*going >= -COAST_M:
                self.returns.append([name, round(p.origin0 - self.target, 3), round(left, 3),
                                     round(now - p.start, 2)])
                self._shorten(now)


def best_tilt(trial):
    """The tilt with the fastest steady forward speed at 300 counts, averaged over the gears."""
    by_k = {}
    for p in trial.pulses:
        found = info(p.name)
        if found is None or found[3] != "push" or p.offset != PUSH:
            continue
        v = getattr(p, "steady", None)
        if v is not None:
            by_k.setdefault(found[2], []).append(v)
    if not by_k:
        return NEUTRAL
    return max(by_k, key=lambda k: statistics.mean(by_k[k]))


def _speed_at(p, t):
    near = [x[2] for x in getattr(p, "trace", []) if x[2] is not None and abs(x[0] - t) <= .15]
    return statistics.median(near) if near else None


def _window(extras, start, end, names):
    """Each named value in effect at start (logged only on change, so possibly long before), then
    every change up to end, as [seconds after start, name, value]."""
    out = []
    for n in names:
        before = _last(extras, start, n)
        if before is not None:
            out.append([0., n, before])
    return out + [[round(t - start, 2), n, v] for t, n, v in extras if start < t <= end and n in names]


def _last(extras, at, name):
    value = None
    for t, n, v in extras:
        if t <= at and n == name:
            value = v
    return value


def result(trial, watch, report_name, clock=time.time):
    """Per condition and probe push, the verdicts, and the numbers FPV reads."""
    extras = getattr(watch, "extras", [])
    floor = sd.moving_floor(trial.noise)
    pushes = []
    for p in trial.pulses:
        found = info(p.name)
        if found is None:
            continue
        size, gear, k, kind = found
        k = trial.best_k if k is None else k
        end = (p.centred or p.start + trial.pulse_of(p)) + REST_S
        trace = getattr(p, "trace", [])
        after = [x[1] for x in trace if p.centred is not None and x[0] >= p.centred - p.start]
        rollback = round(max(0., p.peak_move - after[-1]), 3) if p.offset > 0 and after else None
        steady = getattr(p, "steady", None)
        pushes.append(dict(
            push=p.name, kind=kind, counts=p.offset, gear=gear, gear_name=GEAR_NAMES[gear], tilt_k=k,
            tilt=TILT_NAMES.get(k, f"k{k}"), probe="kbest" in p.name,
            delay_ms=round(p.started_moving*1000) if p.started_moving is not None else None,
            speed_1s_cm_s=_speed_at(p, 1.), speed_2s_cm_s=_speed_at(p, 2.),
            steady_cm_s=None if steady is None else round(steady, 1),
            moved=steady is not None and abs(steady) >= floor,
            moved_m=round(p.moved, 3), rollback_m=rollback,
            pitch_trace=[[t, None if r is None else r/10] for t, _, _, r in trace[::5]],
            gear_readback=dict(sport_mode=_last(extras, end, "sport_mode"),
                               speed_gear=_last(extras, end, "speed_gear")),
            avoidance_flags=_window(extras, p.start, end, ("obstacle_avoidance_flags",)),
            faults=_window(extras, p.start, end, ("hms_event", "hms_active"))))
    out = dict(time=clock(), report=report_name, complete=bool(trial.complete and not trial.reason),
               reason=trial.reason, best_tilt_k=trial.best_k, pushes=pushes, returns=trial.returns)

    main = [x for x in pushes if x["kind"] == "push" and not x["probe"] and x["counts"] == PUSH]
    by_tilt = {}
    for x in main:
        if x["steady_cm_s"] is not None:
            by_tilt.setdefault(x["tilt"], []).append(x["steady_cm_s"])
    means = {t: round(statistics.mean(v), 1) for t, v in by_tilt.items()}
    out["tilt_speeds_cm_s"] = means
    if len(means) >= 2:
        best, worst = max(means, key=means.get), min(means, key=means.get)
        out["tilt_verdict"] = (f"Tilt matters: {best} {means[best]} cm/s against {worst} {means[worst]}."
                               if means[best] - means[worst] >= 3 else
                               f"Tilt made little difference: {means} cm/s.")
    else:
        out["tilt_verdict"] = "Not enough forward pushes to compare tilts."

    at_best = {x["gear_name"]: x for x in main if x["tilt_k"] == trial.best_k}
    speeds = {g: x["steady_cm_s"] for g, x in at_best.items()}
    out["gear_speeds_cm_s"] = speeds
    out["gear_readback"] = {g: x["gear_readback"] for g, x in at_best.items()}
    soft, standard, sport = (speeds.get(n) for n in ("Soft", "Standard", "Sport"))
    if None not in (soft, standard, sport):
        out["gear_verdict"] = (("The gear changes speed: " if sport > standard*1.15 and standard > soft*1.15
                                else "The gear made little or no difference: ")
                               + f"Soft {soft}, Standard {standard}, Sport {sport} cm/s at 300 counts.")
    else:
        out["gear_verdict"] = f"Not every gear ran at the best tilt: {speeds}."

    flags = sorted({v for x in pushes if x["counts"] > 0 for _, _, v in x["avoidance_flags"] if v})
    out["avoidance_flags_seen"] = flags
    out["avoidance_verdict"] = (f"Beni reported avoidance flags {flags} during forward pushes." if flags
                                else "Beni reported no avoidance flags during forward pushes.")

    probe = [x for x in pushes if x["kind"] == "push" and x["probe"]]
    fwd = sorted(x["counts"] for x in probe if x["counts"] > 0 and x["moved"])
    back = sorted(-x["counts"] for x in probe if x["counts"] < 0 and x["moved"])
    out["forward_start"] = fwd[0] if fwd else None
    out["back_start"] = back[0] if back else None
    sport = [x for x in main if x["gear"] == 2]
    out["sport_ok"] = bool(sport and all(x["moved"] for x in sport) and not trial.reason)
    return out


def run(folder, answer=None):
    import gc
    import socket
    from . import paired, paired_runtime, pilot, video_measure as vm
    from .standing_nod import Watch, analyse
    from .standing_video import Camera, spacing
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   FORWARD 2: what tilt and gear do to forward drive, and where each direction starts")
    print()
    print("The Mac takes a standing Beni, holds it still, then in each gear (Standard, Soft, Sport)")
    print("and each tilt (stock centre, level, nose down) pushes 2 s forward at 30%, then backs up")
    print("the same distance. Then small pushes each way to find where the wheels start.")
    print("About four minutes. Mac only. Optional and supervised: FPV never needs it.")
    print("1.5 M CLEAR IN FRONT AND BEHIND, 1 m each side. Nobody near the wheels. Phone in hand.")
    print("It stops by itself if one push moves Beni more than 90 cm, it ends up 1.2 m from the")
    print("start, goes faster than 1.5 m/s, turns more than 25 degrees, or falls out of standing.")
    print("Return here stops: wheels zero at once, then level, then the Mac lets go.")
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    trial = Forward()
    frames = forward_words(runtime[1])
    identity = paired.load_pair(pilot.PROFILE)
    watch = Watch()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    prefix = f"Beni-forward2-{stamp}"
    recorder = vm.RawRecorder(folder / f"{prefix}.hevcraw")
    decoder = vm.LiveDecoder(folder / f"{prefix}-decoder.log", on_shift=trial.yaw.add)
    camera = Camera(recorder, decoder, runtime[1].F_MORE)
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope="standing forward, tilt and gear", variant="FORWARD2", complete=False,
                  plan=[[n, k, s] for n, k, s in trial.plan])
    gc.collect()
    gc.freeze()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            try:
                st.session(robot, identity, runtime, trial, watch, report, camera, channel=0,
                           sizes=trial.allowed, frames=frames)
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
                report["pulses"] = sd.drive_table(trial, watch)
                if link is not None:
                    report["heartbeats"] = spacing([t for t, _ in link.log])
                recorder.close()
                decoder.close()
                path = folder / f"{prefix}.json"
                found = result(trial, watch, path.name)
                report["forward"] = found
                with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                    json.dump(report, out, allow_nan=False, default=str)
                wrote = bool(link is not None and found["pushes"])
                if wrote:
                    st.write_calibration(folder, FORWARD_RESULT, found)
                print()
                print("Result:", report.get("result"))
                for x in found["pushes"]:
                    print(f"  {x['push']:>26}  1 s {x['speed_1s_cm_s']}  2 s {x['speed_2s_cm_s']} cm/s"
                          f"  delay {x['delay_ms']} ms  {'moved' if x['moved'] else 'did not move'}")
                print(found["tilt_verdict"])
                print(found["gear_verdict"])
                print(found["avoidance_verdict"])
                print(f"Forward starts at {found['forward_start']}, backward at {found['back_start']} counts."
                      f" Sport {'shown' if found['sport_ok'] else 'not shown'}.")
                print(f"Saved {path.name}" + (f" and {FORWARD_RESULT}." if wrote else "."))
    finally:
        gc.unfreeze()
        recorder.close()
        decoder.close()
