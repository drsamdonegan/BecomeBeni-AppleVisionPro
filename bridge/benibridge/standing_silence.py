"""SILENCE: what a standing Beni does when its controller suddenly goes quiet.

Driving without the Mac, stage 0. With the headset connected straight
to Beni, nothing else can stop the wheels when the headset app is suspended (headset taken off,
Digital Crown, crash): Beni simply hears nothing. Whether that is safe depends on what Beni does
on silence, which must be measured first. The project's limit is 350 ms from loss of control to
stopped wheels (docs/SAFETY.md).

FORWARD 2's skeleton (camera, level hold, every standing stop, the return push), one condition in
Standard at the level hold, with three silences. During a silence the Mac transmits NOTHING to
Beni (no heartbeat, no acknowledgement, no keep-alive, no retransmission), exactly what a
suspended headset looks like from Beni, while it keeps reading what Beni still sends, so the
status shows Beni's speed through the silence:

    1. still: level hold, 1 s in, 2 s of silence (does Beni stay balanced, does the session survive)
    2. push A: forward 300 counts (15-25 cm/s), 1.2 s in, silence
    3. push B: the same again, to check the first answer
    each push is undone by FORWARD 2's return push afterwards.

A push's silence lasts until the status has shown Beni stopped for STILL_S, or WINDOW at most.
Then the Mac talks again and the word it sends is neutral: the push is over either way, so if Beni
keeps rolling on its last command, the Mac's neutral word stops it about WINDOW after the silence
began (worst case about half a metre of travel). Quitting the bridge instead would not be silence:
the closed socket answers Beni with an ICMP error.

Stops seen during a silence (late status, radio gap) are logged and acted on only if they are still
true SILENCE_GRACE after the Mac talks again: a missing status is the expected effect of silence.
"Wheels stopped" means the speed Beni reports stayed inside the standing noise for STILL_S; the
status speed rocks about +-13 cm/s when standing, so the report also keeps the raw trace and the
verdict says so. Optional and supervised: never part of the FPV path.
"""
from __future__ import annotations

import json
import os
import statistics
import time

from . import standing_drive as sd, standing_forward as fw
from .standing_nod import STANDING
from .standing_turn import NEUTRAL, Stop

SILENCE_RESULT = "silence.json"
STILL_AT, STILL_WINDOW = 1.0, 2.0      # silence 1: seconds into the level hold, and how long
PUSH_AT = 1.2                          # silences 2 and 3: seconds into the push
WINDOW = 2.0                           # the longest a push's silence lasts while Beni still moves
STILL_S = .30                          # stopped once the speed stayed inside the noise this long
CONFIRM_S = .25                        # then quiet this much longer, so the report can show it
SILENCE_GRACE = .6                     # seconds after talking again before a deferred stop counts
LIMIT_MS = 350                         # docs/SAFETY.md acceptance limit
TILT_S, PUSH_STEP_S, REST_S, RETURN_S = 4.0, 3.5, 2.5, 4.0


class Gate:
    """Wraps the robot socket's send. While closed, nothing at all reaches Beni."""

    def __init__(self, send):
        self.real = send
        self.closed_at = None
        self.dropped = 0
        self.passed = 0

    @property
    def closed(self):
        return self.closed_at is not None

    def close(self, now):
        self.closed_at = now

    def open(self):
        self.closed_at = None

    def __call__(self, data):
        if self.closed_at is not None:
            self.dropped += 1
            return len(data)
        self.passed += 1
        return self.real(data)


class QuietSocket:
    """The robot socket as the standing session sees it: receive as usual, send through the gate."""

    def __init__(self, sock, gate):
        self.sock, self.gate = sock, gate

    def fileno(self):
        return self.sock.fileno()

    def recv(self, size):
        return self.sock.recv(size)

    def send(self, data):
        return self.gate(data)


def plan_steps(k=NEUTRAL, push=fw.PUSH, back=fw.RETURN_BACK):
    tag = f"g1 k{k}"
    steps = [(f"tilt {tag}", k, TILT_S)]
    for mark in ("", " @2"):
        steps += [(f"+{push} {tag}{mark}", k, PUSH_STEP_S), (f"rest +{push} {tag}{mark}", k, REST_S),
                  (f"-{back} back {tag}{mark}", k, RETURN_S), (f"rest -{back} back {tag}{mark}", k, REST_S)]
    return steps


class Silence(fw.Forward):
    """FORWARD 2 cut to one condition, with the Mac falling silent three times."""

    def __init__(self, gate):
        super().__init__(gears=(1,), tilts=(NEUTRAL,))
        head, tail = self.plan[:2], self.plan[-2:]
        self.plan = head + plan_steps() + tail
        self.offsets = {n: fw.info(n)[0] for n, _, _ in self.plan if n[0] in "+-"}
        self.allowed = sorted({abs(v) for v in self.offsets.values()})
        self.best_k = NEUTRAL
        self.gate = gate
        self.silences = []            # one dict per silence
        self.silent_steps = set()     # steps whose silence has happened (their push is over)
        self.deferred = []            # (Mac time, reason) of stops seen while silent
        self.reopened_at = None

    # ---- when to fall silent ------------------------------------------------------------------
    def _silence_plan(self):
        """(kind, seconds into the step, longest silence) for the current step, or None."""
        if self.phase in ("check", "settle", "done"):
            return None
        name = self.plan[self.index][0]
        found = fw.info(name)
        if found is None or name.startswith("rest"):
            return None
        if found[3] == "tilt":
            return "still", STILL_AT, STILL_WINDOW
        if found[3] == "push":
            return "push", PUSH_AT, WINDOW
        return None

    def _moving(self, now, watch):
        """None while the status cannot say; True / False from the last STILL_S of speeds."""
        floor = sd.moving_floor(self.noise)
        recent = [r for r in watch.rows if now - STILL_S <= r[0] <= now and r[4] is not None]
        if not recent or now - recent[-1][0] > .25:
            return None
        return any(abs(r[4]) > floor for r in recent)

    def silence_step(self, now, watch):
        plan = self._silence_plan()
        name = self.plan[self.index][0] if plan else None
        if not self.gate.closed:
            if plan and name not in self.silent_steps and self.started is not None \
                    and now - self.started >= plan[1]:
                self.silent_steps.add(name)
                self.gate.close(now)
                self.silences.append(dict(step=name, kind=plan[0], closed_at=now, opened_at=None,
                                          open_reason=None, longest=plan[2]))
                self.note(now, f"silence begins ({plan[0]})")
            return
        s = self.silences[-1]
        held = now - s["closed_at"]
        if s["kind"] == "push" and held >= STILL_S and self._moving(now, watch) is False:
            s.setdefault("seen_still", now)
        else:
            s.pop("seen_still", None)
        # Stay quiet CONFIRM_S longer once stopped, so the report has the readings that show it.
        stopped = "seen_still" in s and now - s["seen_still"] >= CONFIRM_S
        if held >= s["longest"] or stopped or self.phase in ("settle", "done"):
            s["opened_at"] = now
            s["open_reason"] = ("stopped" if stopped else "settle" if self.phase in ("settle", "done")
                                else "window")
            self.gate.open()
            self.reopened_at = now
            self.note(now, f"silence ends after {held*1000:.0f} ms ({s['open_reason']})")

    # ---- the words ----------------------------------------------------------------------------
    def offset(self, now=None):
        if self.phase not in ("check", "settle", "done") and self.plan[self.index][0] in self.silent_steps:
            return 0                  # a push that fell silent is over, whatever Beni did
        return super().offset(now)

    def request(self, now):
        if self.watch is not None:
            self.silence_step(now, self.watch)
        return super().request(now)

    def stop(self, now, reason):
        quiet = self.gate.closed or (self.reopened_at is not None and now - self.reopened_at < SILENCE_GRACE)
        if quiet and self.phase not in ("check", "settle", "done"):
            if not self.deferred or self.deferred[-1][1] != reason:
                self.deferred.append((now, reason))
            return
        super().stop(now, reason)

    def gate_check(self, now):
        """The base trial only consults status inside tick(); a stop deferred while silent is
        acted on here once the grace is over and the status still shows it."""
        if self.watch is None or self.gate.closed or self.reopened_at is None:
            return
        if now - self.reopened_at >= SILENCE_GRACE and self.phase not in ("check", "settle", "done"):
            issue = self.watch.problem(now)
            if issue:
                self.stop(now, issue + " (after a silence)")

    def tick(self, now, watch):
        super().tick(now, watch)
        self.gate_check(now)


def stop_ms(s, rows, floor):
    """Time from the silence to the speed staying inside the noise for STILL_S, from status rows
    (Mac time, ..., speed at index 4) read while the Mac was still quiet. None when the status
    never showed that: a stop that only came after the Mac talked again was the Mac's doing."""
    t0 = s["closed_at"]
    end = s["opened_at"] if s["opened_at"] is not None else t0 + s["longest"]
    seen = [(r[0], r[4]) for r in rows if t0 <= r[0] <= end + .02 and r[4] is not None]
    for i, (t, _) in enumerate(seen):
        window = [v for tt, v in seen[i:] if tt <= t + STILL_S]
        if seen[-1][0] < t + STILL_S - .05:
            break
        if window and all(abs(v) <= floor for v in window):
            return round((t - t0)*1000)
    return None


def result(trial, watch, report_name, clock=time.time):
    floor = sd.moving_floor(trial.noise)
    out = []
    for s in trial.silences:
        t0 = s["closed_at"]
        end = s["opened_at"] if s["opened_at"] is not None else t0 + s["longest"]
        before = [r[4] for r in watch.rows if t0 - .4 <= r[0] < t0 and r[4] is not None]
        during = [r for r in watch.rows if t0 <= r[0] <= end]
        after = [r for r in watch.rows if end < r[0] <= end + 1.5]
        states = sorted({r[3] for r in during + after if r[3] is not None})
        ms = stop_ms(s, watch.rows, floor) if s["kind"] == "push" else None
        pitch = [r[5] for r in during if r[5] is not None]
        out.append(dict(
            step=s["step"], kind=s["kind"], silent_ms=round((end - t0)*1000), ended_by=s["open_reason"],
            speed_before_cm_s=round(statistics.median(before), 1) if before else None,
            status_rows_while_silent=len(during),
            last_status_ms=round((during[-1][0] - t0)*1000) if during else None,
            stop_ms=ms, within_limit=(ms is not None and ms <= LIMIT_MS) if s["kind"] == "push" else None,
            pitch_deg=dict(min=min(pitch)/10, max=max(pitch)/10) if pitch else None,
            robot_states=states,
            trace=[[round((r[0] - t0)*1000), r[4], r[5], r[3]] for r in watch.rows
                   if t0 - .5 <= r[0] <= end + 1.5][:200]))
    pushes = [x for x in out if x["kind"] == "push"]
    measured = [x for x in pushes if x["stop_ms"] is not None]
    if len(pushes) < 2:
        verdict = "Not enough silences ran to judge."
    elif len(measured) < len(pushes):
        blind = [x["step"] for x in pushes if x["stop_ms"] is None]
        verdict = (f"FAIL: Beni was not seen to stop while the Mac was quiet on {', '.join(blind)} "
                   "(it rolled on, or its status stopped first; the Mac's own word stopped it afterwards). "
                   "Unless a supervised repeat shows otherwise, driving keeps an independent relay and the "
                   "headset alone is for looking and talking.")
    elif all(x["within_limit"] for x in measured):
        verdict = (f"PASS: Beni stopped by itself within {max(x['stop_ms'] for x in measured)} ms of silence "
                   f"in every push (limit {LIMIT_MS} ms). Direct headset driving may proceed to its own gate.")
    else:
        verdict = (f"FAIL: Beni took {max(x['stop_ms'] for x in measured)} ms to stop after silence "
                   f"(limit {LIMIT_MS} ms). Driving keeps an independent relay; the headset alone is for "
                   "looking and talking.")
    still = next((x for x in out if x["kind"] == "still"), None)
    return dict(report=report_name, date=clock(), noise_floor_cm_s=round(floor, 1), silences=out,
                verdict=verdict, passed=verdict.startswith("PASS"),
                still_ok=bool(still and still["robot_states"] == [STANDING]),
                deferred_stops=[[round((t - trial.began)*1000), r] for t, r in trial.deferred],
                caveat=("Speed comes from Beni's own status, which rocks about +-13 cm/s when standing; "
                        "the person watching confirms what the wheels did."))


def run(folder, answer=None):
    import gc
    import socket
    from . import paired, paired_runtime, pilot, video_measure as vm
    from . import standing_turn as st
    from .standing_nod import Watch, analyse
    from .standing_video import Camera, spacing
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   SILENCE: what Beni does when its controller suddenly goes quiet")
    print()
    print("Needed before the headset can drive Beni without the Mac. The Mac takes a standing Beni,")
    print("holds it level, then goes completely quiet three times, as a headset does when it is")
    print("taken off: once standing still, then twice in the middle of a slow push forward (30%).")
    print("The Mac keeps reading Beni's speed while it is quiet. After at most 2 s it talks again")
    print("and stops the wheels itself. About 45 seconds. Mac only.")
    print("1.5 M CLEAR IN FRONT AND BEHIND, 1 m each side. Nobody near the wheels. Phone in hand.")
    print("Watch the wheels: did they stop the moment the Mac went quiet, or keep rolling?")
    print("Return here stops: wheels zero at once, then level, then the Mac lets go.")
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    frames = fw.forward_words(runtime[1], gears=(1,), tilts=(NEUTRAL,))
    identity = paired.load_pair(pilot.PROFILE)
    watch = Watch()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    prefix = f"Beni-silence-{stamp}"
    recorder = vm.RawRecorder(folder / f"{prefix}.hevcraw")
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope="standing silence (controller goes quiet)", variant="SILENCE", complete=False)
    gc.collect()
    gc.freeze()
    trial = None
    decoder = None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            gate = Gate(robot.send)
            trial = Silence(gate)
            report["plan"] = [[n, k, s] for n, k, s in trial.plan]
            decoder = vm.LiveDecoder(folder / f"{prefix}-decoder.log", on_shift=trial.yaw.add)
            camera = Camera(recorder, decoder, runtime[1].F_MORE)
            try:
                st.session(QuietSocket(robot, gate), identity, runtime, trial, watch, report, camera,
                           channel=0, sizes=trial.allowed, frames=frames)
                report["result"] = trial.reason or "sequence complete"
            except (KeyboardInterrupt, Exception) as exc:
                report["result"] = str(exc) if isinstance(exc, Stop) else type(exc).__name__
                raise
            finally:
                gate.open()                       # the closing level words always go out
                link = report.pop("_link", None)
                report["complete"] = bool(trial.complete and not trial.reason
                                          and report.get("result") == "sequence complete")
                report["events_ms"] = trial.events
                report.update(analyse(watch, trial, False))
                report["gate"] = dict(dropped=gate.dropped, passed=gate.passed)
                if link is not None:
                    report["heartbeats"] = spacing([t for t, _ in link.log])
                found = result(trial, watch, f"{prefix}.json")
                report["silence"] = found
                path = folder / f"{prefix}.json"
                with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                    json.dump(report, out, allow_nan=False, default=str)
                st.write_calibration(folder, SILENCE_RESULT, found)
                print()
                print("Result:", report.get("result"))
                for x in found["silences"]:
                    print(f"  {x['step']:>22}  quiet {x['silent_ms']} ms ({x['ended_by']})"
                          f"  speed before {x['speed_before_cm_s']} cm/s  stopped after {x['stop_ms']} ms"
                          f"  status rows while quiet {x['status_rows_while_silent']}"
                          f"  states {x['robot_states']}")
                print(found["verdict"])
                print(found["caveat"])
                print(f"Saved {path.name} and {SILENCE_RESULT}.")
    finally:
        gc.unfreeze()
        recorder.close()
        if decoder is not None:
            decoder.close()
