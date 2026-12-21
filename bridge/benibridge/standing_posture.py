"""SIT or STAND from the Mac, so the phone app need not be opened.

Beni stands and folds on heartbeat bit 59 (pinned core "islock"; nebi "stand_up_fold"), a
LATCHED level: a 0 -> 1 edge folds Beni, a 1 -> 0 edge stands it up, and Beni remembers the last
value across sessions (nebi domains/motion.py:61-73, types.py:206). So the first words always
match Beni's current latch, and only one deliberate edge is ever sent.

Exactly two kinds of audited word:
  standing  our standing words (islock 0, nav_flag 1, sticks centred, pitch k 0..4 above centre),
            byte for byte the ones every standing test sends.
  folded    the folded pan's locked word with sticks centred (islock 1, min_turn_mode 1,
            nav_flag 1), sent to this Beni on hardware many times: Pilot's own locked idle shape
            (media.idle_locked) with our gear. It differs from standing k=0 in bits 59 and 60 only.

SIT:   needs standing (state 3) steady 1.5 s, no fault, battery >= 26%, fresh status. Standing
       k=0 for 0.5 s (baseline), then folded words until state 0 with is_locked 1 holds for
       1.0 s (15 s at most), then 1 s more, then let go.
STAND: needs folded (state 0, is_locked 1) steady 1.5 s, no fault, not charging, battery >= 30%,
       fresh status, and STAND typed after the clearance warning. Folded words 0.5 s (baseline),
       then standing k=0 until state 3, no fault and |roll| <= 8 deg hold for 1.5 s (20 s at
       most), then level with the usual keep-alive for 2 s, then the usual gentle let-go.

Any abort (fault, stale status, timeout, Return, Ctrl-C) sends folded words (3 s after SIT,
5 s after STAND) and lets go. Folding is the safe direction: an abort never drops bit 59.
Bit 58 is always 0. Forward, sideways and turn sticks are always centre.
"""
from __future__ import annotations

import gc
import math
import json
import os
import signal
import socket
import statistics
import sys
import time
from pathlib import Path

from . import paired, paired_runtime, pilot
from .feedback import BATCH, MODE, POWER, ROBOT
from .pan_trial import words as folded_words
from .standing_nod import CENTRE, PERIOD, RAMP, SETTLE, StandingLink, Stop, Watch, words

STANDING, FOLDED = 3, 0
NEUTRAL = 4               # level, as RANGE and the follow
COUNTDOWN = 3.            # FPV: seconds of countdown before a folded Beni is stood up
CHECK = 12.               # seconds for a steady starting status before anything is sent
STEADY = 1.5              # seconds of the starting status
BASELINE = .5             # seconds of words matching Beni's latch before the edge
SIT_DONE, SIT_TIMEOUT, SIT_AFTER, SIT_ABORT = 1.0, 15., 1.0, 3.
STAND_DONE, STAND_TIMEOUT, STAND_HOLD, STAND_ABORT = 1.5, 20., 2.0, 5.
ROLL_DONE = 80            # tenths of a degree
STALE = dict(body=.5, mode=1.0, power=3.5)
SIT_BATTERY, STAND_BATTERY = 26, 30
DITHER = 1.0
FOLD = "fold"             # key of the folded word; standing words are keyed by k


def posture_words(media):
    """The whole allowlist: standing k 0..4 and the folded word, audited before anything is sent."""
    standing = words(media, NEUTRAL)
    result = {k: standing[k] for k in range(0, NEUTRAL+1)}
    fold = folded_words(media)[0]
    expected = (1000 | 1000 << 11 | 1000 << 22 | CENTRE << 33 | 31 << 39 | 16 << 45 | 1 << 56
                | 1 << 59 | 1 << 60)
    if fold != expected.to_bytes(8, "little"):
        raise Stop("Unexpected folded word")
    if int.from_bytes(fold, "little") ^ int.from_bytes(result[0], "little") != (1 << 59 | 1 << 60):
        raise Stop("Folded and standing words differ beyond the stand/fold bit")
    for key, raw in list(result.items()) + [(FOLD, fold)]:
        hb = media.RcHeartbeat.unpack(raw)
        folded = key == FOLD
        if (hb.ch0, hb.ch1, hb.ch2) != (1000, 1000, 1000) or hb.ispause or hb.jump_cmd \
                or hb.flip_cmd or hb.jump_mode or hb.third_person_mode or hb.no_liveview \
                or hb.max_speed or hb.roll != 31 or hb.height != 16 or hb.nav_flag != 1 \
                or hb.islock != folded or hb.min_turn_mode != folded \
                or hb.ch3 != CENTRE + (0 if folded else key):
            raise Stop("Unexpected posture word")
    result[FOLD] = fold
    if len(set(result.values())) != len(result):
        raise Stop("Unexpected posture word")
    return result


class Posture:
    """One transition. Status can only end it or turn it into a fold, never repeat or extend it."""

    def __init__(self, goal, ensure=False, say=print):
        if goal not in ("SIT", "STAND"):
            raise ValueError(goal)
        if ensure and goal != "STAND":
            raise ValueError("ensure is for STAND")
        self.goal = goal
        self.ensure = ensure          # FPV: already standing = done, nothing sent; folded = stand
        self.say = say
        self.already = False
        self.counted = None           # seconds of the countdown already printed
        self.phase = "check"
        self.began = self.started = None
        self.ok_since = None
        self.reason = None
        self.aborted = False
        self.complete = False
        self.events = []
        self.k = 0
        self.moved = None
        self.dither = False
        self.edge_at = None
        self.states = []              # [Mac time, robot_state, is_locked] at each change
        self.reached = None           # seconds from the edge to the goal status first holding

    # ---- status -------------------------------------------------------------------------------
    def note(self, now, text):
        self.events.append([round((now-(self.began or now))*1000), text])

    def latest(self, watch, now):
        """(body, mode, power) fields, or a reason they cannot be trusted."""
        latest = watch.feedback.latest
        for topic, limit, label in ((ROBOT, STALE["body"], "Body"), (MODE, STALE["mode"], "Mode"),
                                    (POWER, STALE["power"], "Power")):
            if topic not in latest or not 0 <= now-latest[topic][0] <= limit:
                return label + " status missing or late"
        if watch.unreadable or any(watch.feedback.rejected.values()):
            return "Unreadable status"
        return tuple(latest[k][1] for k in (ROBOT, MODE, POWER))

    @staticmethod
    def fault(body, power):
        if body.get("abnormal_flags") != 0:
            return f"Body reports a fault ({body.get('abnormal_flags')})"
        if power.get("abnormal_flags") != 0 or "power_bits" not in power:
            return "Power reports a fault or is unknown"
        return None

    def starting(self, watch, now):
        """Why Beni may not start this transition, or None."""
        status = self.latest(watch, now)
        if isinstance(status, str):
            return status
        body, mode, power = status
        issue = self.fault(body, power)
        if issue:
            return issue
        soc = power.get("soc", 0)
        battery = SIT_BATTERY if self.goal == "SIT" else STAND_BATTERY
        if not battery <= soc <= 100:
            return f"Battery {soc}% (needs {battery}%)"
        state, locked = body.get("robot_state"), mode.get("is_locked")
        if self.goal == "SIT" and (state != STANDING or locked != 0):
            return f"Beni is not standing (state {state}, locked {locked})"
        if self.goal == "STAND":
            if state != FOLDED or locked != 1:
                return f"Beni is not folded (state {state}, locked {locked})"
            if power.get("power_bits", 0) & 2:
                return "Beni is charging. Unplug the cable first"
        if BATCH in watch.feedback.latest and max(abs(watch.feedback.latest[BATCH][1][k])
                                                  for k in ("left_rad_s", "right_rad_s")) > 6:
            return "Wheels turning fast"
        return None

    def reached_goal(self, body, mode):
        if self.goal == "SIT":
            return body.get("robot_state") == FOLDED and mode.get("is_locked") == 1
        roll = body.get("roll_angle")
        return (body.get("robot_state") == STANDING and roll is not None and abs(roll) <= ROLL_DONE)

    # ---- sequence -----------------------------------------------------------------------------
    def stop(self, now, reason):
        """Return, Ctrl-C or a problem. Before anything is sent: done. Otherwise fold."""
        if self.phase in ("done",):
            return
        self.reason = self.reason or reason
        self.note(now, "stopped: " + reason)
        if self.phase == "check":
            self.phase = "done"
        elif self.phase != "abort":
            self.phase, self.started, self.aborted = "abort", now, True
            self.note(now, "folding")

    def tick(self, now, watch):
        if self.began is None:
            self.began = self.started = now
        status = self.latest(watch, now)
        if not isinstance(status, str):
            body, mode, _ = status
            key = [body.get("robot_state"), mode.get("is_locked")]
            if not self.states or self.states[-1][1:] != key:
                self.states.append([now, *key])
        if self.phase == "check" and self.ensure and not isinstance(status, str):
            body, mode, _ = status
            if (body.get("robot_state") == STANDING and mode.get("is_locked") == 0
                    and self.fault(body, status[2]) is None):
                self.ok_since = self.ok_since if self.counted is None else None
                if self.ok_since is None:
                    self.ok_since = now
                if now - self.ok_since >= STEADY:
                    self.phase, self.complete, self.already = "done", True, True
                    self.note(now, "already standing: nothing sent")
                return
        if self.phase == "check":
            issue = self.starting(watch, now)
            if issue:
                self.ok_since = None
                if now - self.began > CHECK:
                    self.stop(now, issue)
                return
            if self.ok_since is None:
                self.ok_since = now
            wait = STEADY + (COUNTDOWN if self.ensure else 0)
            if self.ensure and now - self.ok_since >= STEADY:
                left = math.ceil(wait - (now - self.ok_since))
                if self.counted is None:
                    self.say("  Beni will stand up: keep 1 m clear. Press Return to cancel.")
                    self.counted = left + 1
                if 0 < left < self.counted:
                    self.say(f"  {left}…")
                    self.counted = left
            if now - self.ok_since >= wait:
                self.phase, self.started = "baseline", now
                self.note(now, "status steady, baseline words begin")
            return
        if self.phase == "abort":
            if now - self.started >= (SIT_ABORT if self.goal == "SIT" else STAND_ABORT):
                self.phase = "done"
                self.note(now, "folded words sent, letting go")
            return
        if self.phase == "done":
            return
        if isinstance(status, str):
            self.stop(now, status)
            return
        body, mode, power = status
        issue = self.fault(body, power)
        if issue:
            self.stop(now, issue)
            return
        if self.phase == "baseline" and now - self.started >= BASELINE:
            self.phase, self.started, self.edge_at, self.ok_since = "move", now, now, None
            self.note(now, "fold requested" if self.goal == "SIT" else "stand requested")
        elif self.phase == "move":
            timeout = SIT_TIMEOUT if self.goal == "SIT" else STAND_TIMEOUT
            if self.reached_goal(body, mode):
                if self.ok_since is None:
                    self.ok_since = now
                    if self.reached is None:
                        self.reached = now - self.edge_at
                if now - self.ok_since >= (SIT_DONE if self.goal == "SIT" else STAND_DONE):
                    self.phase, self.started = ("after" if self.goal == "SIT" else "hold"), now
                    self.moved = now
                    self.note(now, "folded" if self.goal == "SIT" else "standing")
            else:
                self.ok_since = None
                if now - self.started >= timeout:
                    self.stop(now, f"{'Fold' if self.goal == 'SIT' else 'Stand'} not confirmed"
                                   f" within {timeout:.0f} s")
        elif self.phase == "after" and now - self.started >= SIT_AFTER:
            self.phase, self.complete = "done", True
            self.note(now, "sequence finished")
        elif self.phase == "hold":
            if body.get("robot_state") != STANDING:
                self.stop(now, f"Beni stopped standing (state {body.get('robot_state')})")
            elif now - self.started >= STAND_HOLD:
                self.phase, self.started = "end", now
        elif self.phase == "end":
            if self.k:
                self.started = now
            elif now - self.started >= SETTLE:
                self.phase, self.complete = "done", True
                self.note(now, "sequence finished")

    def request(self, now):
        """The word for this heartbeat: FOLD or a standing pitch count. None: nothing may be sent."""
        if self.phase in ("check", "done"):
            return None
        if self.phase == "abort":
            return FOLD
        sit = self.goal == "SIT"
        if self.phase == "baseline":
            return 0 if sit else FOLD
        if self.phase == "move":
            return FOLD if sit else 0
        if self.phase == "after":
            return FOLD
        # STAND hold and end: one count per RAMP to level, the keep-alive dither, then back to 0.
        base = NEUTRAL if self.phase == "hold" else 0
        if self.phase != "hold":
            self.dither = False
        want = base - (1 if self.dither else 0)
        if self.phase == "hold" and self.k == want and self.moved is not None and now-self.moved >= DITHER:
            self.dither = not self.dither
            want = base - (1 if self.dither else 0)
            self.moved = now
        if self.k != want and (self.moved is None or now-self.moved >= RAMP):
            self.k += 1 if want > self.k else -1
            self.moved = now
        return self.k

    def final(self):
        """The word to keep sending when letting go: the latch Beni should keep."""
        return 0 if self.goal == "STAND" and self.complete else FOLD


class PostureLink(StandingLink):
    """StandingLink with the posture allowlist. Letting go never sends a stand edge by accident."""

    def __init__(self, send, identity, watch, transport, media, trial):
        super().__init__(send, identity, watch, transport, media, NEUTRAL)
        self.frames = posture_words(media)
        self.trial = trial

    def _send(self, k):
        if k not in self.frames:
            raise Stop("Unexpected posture word")
        super()._send(k)

    def close(self, sleep=time.sleep):
        """After a clean run: five more of the final word. After an interrupted one: fold words."""
        try:
            if sum(self.sent.values()) and self.ready:
                trial = self.trial
                clean = trial.phase == "done"
                word = trial.final() if clean else FOLD
                count = 5 if clean else int((SIT_ABORT if trial.goal == "SIT" else STAND_ABORT)/PERIOD)
                if not clean:
                    trial.aborted = True
                    trial.reason = trial.reason or "Interrupted"
                for _ in range(count):
                    self._send(word)
                    self.log.append((time.monotonic(), word))
                    sleep(PERIOD)
        finally:
            self.core.close()


def session(robot, identity, runtime, trial, watch, report, clock=time.monotonic, keys=sys.stdin):
    import select

    link = None
    last = None
    try:
        link = PostureLink(robot.send, identity, watch, *runtime, trial)
        report["_link"] = link
        while trial.phase != "done":
            ready, _, _ = select.select([robot, keys], [], [], .003)
            now = clock()
            if keys in ready:
                keys.readline()
                trial.stop(now, "Stopped in Terminal")
            if robot in ready:
                link.receive(robot.recv(65535), now)
            link.update(trial, clock())
            if trial.phase != last:
                last = trial.phase
                print(f"  {PHASES.get(last, last)}", flush=True)
    finally:
        if link:
            link.close()
            report["sent"] = {str(k): v for k, v in sorted(link.sent.items(), key=str)}
            report["authenticated"] = link.authenticated


PHASES = dict(check="Reading status. Nothing sent yet.",
              baseline="Matching Beni's current stand/fold setting.",
              move="Transition requested. Watch Beni.",
              after="Folded. Holding briefly, then letting go.",
              hold="Standing. Holding level briefly.",
              end="Back to level, then letting go.",
              abort="Folding Beni (safe direction), then letting go.",
              done="Done.")


def parse(answer):
    word = answer.strip().upper()
    if word in ("SIT", "STAND"):
        return word
    raise Stop("Cancelled")


def build_report(trial, watch, link, report):
    origin = trial.began or 0.
    rel = lambda t: round((t-origin)*1000)  # noqa: E731
    report["events_ms"] = trial.events
    report["state_changes_ms"] = [[rel(t), s, lock] for t, s, lock in trial.states]
    seen = {s for _, s, _ in trial.states}
    report["states_seen"] = sorted(s for s in seen if s is not None)
    report["intermediate_states_seen"] = sorted(s for s in seen if s in (1, 2))
    report["reached_s"] = round(trial.reached, 2) if trial.reached is not None else None
    report["edge_ms"] = rel(trial.edge_at) if trial.edge_at is not None else None
    report["folded_again"] = bool(trial.aborted and link is not None and sum(link.sent.values()))
    report["columns"] = ["ms", "phase", "request", "state", "cm_s", "pitch_tenths", "roll_tenths",
                         "heading_tenths", "height", "trip_m", "session_m"]
    report["rows"] = [[rel(r[0]), *r[1:]] for r in watch.rows]
    report["modes"] = [[rel(m[0]), *m[1:]] for m in watch.modes]
    if link is not None:
        report["words_ms"] = [[rel(t), k] for t, k in link.log]
        gaps = [b[0]-a[0] for a, b in zip(link.log, link.log[1:])]
        report["heartbeat_ms"] = (dict(median=round(statistics.median(gaps)*1000, 1),
                                       max=round(max(gaps)*1000, 1)) if gaps else None)


def run(folder, goal=None, ensure=False):
    """goal None: ask. The Beni console passes the word already typed.
    ensure (FPV): stand only if Beni is folded, after a countdown; already standing sends nothing.
    Returns True when Beni ends standing (or folded, for SIT) by the status."""
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   Stand or sit from the Mac   •   Supervised test")
    print()
    print("SIT folds a standing Beni. STAND stands a folded Beni up. Mac only, no headset.")
    print("Close Pilot fully first and keep the phone in your hand. Only the Mac on Beni Wi-Fi.")
    print("The Mac first checks Beni is steady in the starting position and sends nothing until then.")
    print("If anything goes wrong, or you press Return, the Mac folds Beni (the safe direction).")
    print()
    print("Before STAND: one metre clear all round, legs free, charging cable unplugged,")
    print("nobody near the wheels. Beni homes its motors, unfolds and balances.")
    if goal is None:
        goal = parse(input("\nType SIT or STAND, or Return to cancel > "))
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    posture_words(runtime[1])
    identity = paired.load_pair(pilot.PROFILE)
    watch, trial = Watch(), Posture(goal, ensure)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope="standing posture", goal=goal, complete=False,
                  words=dict(standing="islock 0, nav_flag 1, sticks 1000, ch3 31+k (k 0..4)",
                             folded="folded pan word: islock 1, min_turn_mode 1, nav_flag 1, sticks 1000"),
                  limits=dict(steady_s=STEADY, baseline_s=BASELINE, sit_done_s=SIT_DONE,
                              sit_timeout_s=SIT_TIMEOUT, stand_done_s=STAND_DONE,
                              stand_timeout_s=STAND_TIMEOUT, roll_done_tenths=ROLL_DONE,
                              stale_s=STALE, battery=dict(sit=SIT_BATTERY, stand=STAND_BATTERY)))
    gc.collect()
    gc.freeze()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            try:
                session(robot, identity, runtime, trial, watch, report)
                report["result"] = trial.reason or "sequence complete"
            except (KeyboardInterrupt, Exception) as exc:
                report["result"] = str(exc) if isinstance(exc, Stop) else type(exc).__name__
                raise
            finally:
                link = report.pop("_link", None)
                report["complete"] = bool(trial.complete and not trial.aborted)
                report["already_standing"] = trial.already
                build_report(trial, watch, link, report)
                path = folder / f"Beni-posture-{stamp}.json"
                with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                    json.dump(report, out, allow_nan=False, default=str)
                print()
                print("Result:", report.get("result"), " Goal:", goal)
                if report["folded_again"]:
                    print("Beni was sent fold requests to end safely. Check it is folded.")
                print(f"States seen {report['states_seen']} (in between: {report['intermediate_states_seen']})."
                      f" Goal status first held {report['reached_s']} s after the request.")
                print(f"State changes (ms, state, locked): {report['state_changes_ms']}")
                print(f"Words sent {report.get('sent')}. Heartbeats {report.get('heartbeat_ms')}.")
                print(f"Saved {path.name}. Check by sight what Beni actually did.")
    finally:
        gc.unfreeze()
    return bool(trial.complete and not trial.aborted and not trial.reason)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(Path(sys.argv[1]))
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (Stop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)
    finally:
        print("Rejoin normal Wi-Fi when finished.")
