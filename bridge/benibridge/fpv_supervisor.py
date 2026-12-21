"""BecomeBeni's run: it ends only on Stop in the headset or Return/QUIT on the Mac.

Beni may be piloted from some distance away, so reconnects must be robust: after a lapse in the
connection the run waits and rejoins by itself, and the app never needs reopening.

The supervisor keeps the headset port, the paired headset and the console for the whole run.
Each stretch of driving is a segment: a fresh owner session with Beni, a fresh FPV trial (status
check, centre, follow) and fresh pictures. A segment that ends for any reason other than the two
ends above is followed by the next one:

    Beni link lost (status missing or late, owner session lost or refused): the headset is told,
        and the owner session is re-opened 2 s later, then every 2 s, forever; each refusal is
        logged with its time. A new segment waits for steady status like the first.
    A real fault (not standing, a body or battery fault, roll): driving stops with the reason
        shown in the headset; the next segment starts once the status is good again.
    The headset silent: wheels zero at 0.25 s (the drive gate) and the look holds still. After
        AWAY (10 minutes) Beni sits down safely and the Mac keeps waiting; Stand in the headset
        stands it up again and FPV carries on.

A fresh hello from the paired headset is accepted from any address (no code: a session key from
the provisioned base key and both sides' nonces). The Mac advertises itself as _benifpv._udp
(dns-sd -R) so the app finds it on any network; a typed address still works. Driving needs a
fresh both-hands pinch after every reconnect (DriveLook.armed). Bits 54-55 are never sent.
"""
from __future__ import annotations

import select
import os
from pathlib import Path
import subprocess
import sys
import time

from .pan_trial import Stop as HeadsetStop

RETRY = 2.                     # s between owner-session attempts after Beni is lost
AWAY = 600.                    # s without the headset before Beni sits down safely
STATE_EVERY = .5               # s between state packets to the headset
END = ("Stopped by headset", "Stopped in Terminal", "Cancelled")
FATAL = ("Unexpected", "Invalid", "Wrong Beni Pan mode", "Requests disabled", "Publications disabled")
LOST = ("status missing or late", "Robot link lost", "Robot disconnected", "Robot closed session",
        "Owner authentication timed out", "Owner transport fault", "Radio gap", "Unreadable status",
        "Beni not found", "No route", "network")
NOT_STANDING = "Beni is not standing"


def classify(reason):
    """end / fatal / away / sit / lost / folded / fault for why a segment ended."""
    text = reason or ""
    if any(text.startswith(e) for e in END):
        return "end"
    if text == "Headset away":
        return "away"
    if text == "Sit requested":
        return "sit"
    if any(text.startswith(f) for f in FATAL):
        return "fatal"
    if any(x in text for x in LOST):
        return "lost"
    if text.startswith(NOT_STANDING):
        return "folded"
    return "fault"


class Advertiser:
    """The Mac as _benifpv._udp on every network, while the run lasts (macOS dns-sd)."""

    def __init__(self, port, name="BecomeBeni Mac", spawn=subprocess.Popen, owner=None):
        # A small shell keeps dns-sd only while this program lives, so a crash never leaves a
        # stale advert behind (it checks every 2 s).
        owner = os.getpid() if owner is None else owner
        script = (f'dns-sd -R "{name}" _benifpv._udp local {int(port)} >/dev/null 2>&1 & d=$!; '
                  f'trap "kill $d 2>/dev/null; exit 0" TERM; '
                  f'while kill -0 {int(owner)} 2>/dev/null && kill -0 $d 2>/dev/null; do sleep 2; done; '
                  f'kill $d 2>/dev/null')
        self.proc = None
        try:
            self.proc = spawn(["/bin/sh", "-c", script], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL)
        except OSError:
            self.proc = None

    def close(self):
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=3)
            except Exception:
                pass
            self.proc = None


class Supervisor:
    """Segments until the headset's Stop or the Mac's Return. No robot I/O of its own: open_robot,
    make_segment and posture are given (real sockets, or PRACTICE's stand-in)."""

    def __init__(self, head, handset, make_segment, open_robot, run_segment, posture=None,
                 clock=time.monotonic, keys=sys.stdin, log=print, retry=RETRY, away=AWAY,
                 sleep_step=.003, voice=None, make_voice=None):
        self.head, self.handset = head, handset
        self.voice, self.make_voice = voice, make_voice   # fpv_voice.FpvVoice, link -> Beni voice
        self.mode = "beni"            # "practice" with the stand-in: the app shows it
        self.options = {"walls": 1}
        self.speed_box = None          # the FPV view's top speed (normal|fast), shared with trials    # sent as "opts": walls=0|1, noise=off|low|high
        self.carry = False             # the headset had begun before this segment (no Begin)
        self.make_segment, self.open_robot, self.run_segment = make_segment, open_robot, run_segment
        self.posture = posture
        self.clock, self.keys, self.log = clock, keys, log
        self.retry, self.away = retry, away
        self.sleep_step = sleep_step
        self.state, self.detail = "waiting", "Open BecomeBeni on the Vision Pro."
        self.ended = None
        self.segments = []            # [start, end, reason, kind]
        self.refusals = []            # [Mac time, reason] of each failed owner-session attempt
        self.states = []              # [Mac time, state, detail]
        self.sat = False
        self.failures = 0             # owner-session attempts in a row that failed
        self.state_at = 0.
        self.runner = None

    # ---- the headset, between and during segments -----------------------------------------
    def set_state(self, state, detail=""):
        if (state, detail) != (self.state, self.detail):
            self.state, self.detail = state, detail
            self.states.append([round(self.clock(), 3), state, detail])
            self.log(f"  {state}: {detail}" if detail else f"  {state}")
            self.state_at = 0.

    def tell(self, now):
        if self.handset.peer is None or now - self.state_at < STATE_EVERY:
            return
        self.state_at = now
        try:
            self.head.sendto(self.handset.state(self.state, self.detail), self.handset.peer)
            h = self.handset
            self.head.sendto(h.sign(f"pan1 {h.sid} mode {self.mode}".encode()), h.peer)
            if self.speed_box is not None:
                self.options["speed"] = self.speed_box.get("speed")   # the top speed in use
                off = self.speed_box.get("fast_off")
                if off:
                    self.options["fastoff"] = off                     # Fast gives nothing this run
                else:
                    self.options.pop("fastoff", None)
            cleaner = getattr(self.voice, "cleaner", None)
            if cleaner is not None:
                self.options["noise"] = cleaner.level        # the level in use: the app shows it
            opts = " ".join(f"{k}={v}" for k, v in sorted(self.options.items()))
            self.head.sendto(h.sign(f"pan1 {h.sid} opts {opts}".encode()), h.peer)
        except OSError:
            pass

    def requests(self):
        out, self.handset.requests[:] = list(self.handset.requests), []
        return [w for _, w in out]

    def idle(self, seconds, until=None):
        """Service the headset and the console for seconds (or until until() is true). The
        headset's Stop or the Mac's Return ends the run."""
        from .standing_follow import flush
        end = self.clock() + seconds
        while self.ended is None and self.clock() < end:
            ready, _, _ = select.select([x for x in (self.head, self.keys) if x is not None], [], [],
                                        self.sleep_step)
            now = self.clock()
            if self.keys in ready:
                self.keys.readline()
                self.ended = "Stopped in Terminal"
                return
            if self.head in ready:
                try:
                    data, peer = self.head.recvfrom(1024)
                    self.handset.read(data, peer, now)
                except HeadsetStop as exc:
                    self.ended = str(exc)
                    return
                except OSError:
                    pass
            if self.voice is not None:
                self.voice.update(now)
            flush(self.head, self.handset)
            self.tell(now)
            if until is not None and until():
                return

    def watch_over(self, runner, now):
        """Each loop of a segment: away, sit requests and the state for the headset."""
        trial = runner.trial
        if self.voice is not None:
            link = getattr(runner, "link", None)
            if link is not None and getattr(link, "ready", False) and self.make_voice is not None:
                if getattr(link, "_voice", None) is None:
                    try:
                        link._voice = self.make_voice(link)
                    except Exception as exc:          # voice never stops FPV
                        link._voice = False
                        self.voice.note(f"voice unavailable: {exc}")
                if link._voice:
                    self.voice.attach(link._voice)
            self.voice.update(now)
        heard = self.handset.last_heard
        if trial.phase in ("center", "follow"):
            if heard is not None and now - heard > self.away:
                trial.stop(now, "Headset away")
            for word in self.requests():
                if word == "sit":
                    trial.stop(now, "Sit requested")
        phase = trial.phase
        if phase == "follow":
            self.set_state("running", "")
        elif phase == "check" and getattr(trial, "waiting_steady", False):
            self.set_state("connecting", "Waiting for Beni to steady")
        elif phase in ("check", "center"):
            self.set_state("connecting", "Reading Beni's status")
        elif phase == "wait" and self.carry and getattr(self.handset, "began", False):
            # The headset rejoined saying it had begun this run, after a fault or a lost link:
            # carry on past the Begin wait (look and picture then follow its answers).
            trial.phase = "check"
            trial.note(now, "headset began (carried across a rejoin)")
            self.set_state("connecting", "Resuming: look and picture come back by themselves")
        elif phase == "wait":
            # After a fault or a lost link in a run the headset had begun, the headset is still
            # begun: its next answer carries on (no Begin). Only a first start, or one after a
            # sit or a stand, waits for Begin.
            self.set_state("connecting", "Resuming: look and picture come back by themselves"
                           if self.carry else "Beni ready, waiting for the headset (Begin)")
        self.tell(now)

    # ---- the run --------------------------------------------------------------------------
    def run(self):
        while self.ended is None:
            if self.handset.peer is None:
                self.set_state("waiting", "Open BecomeBeni on the Vision Pro.")
                self.idle(3600., until=lambda: self.handset.peer is not None)
                continue
            if self.sat:
                self.set_state("sitting", "Beni sat down. Tap Stand to carry on.")
                self.idle(3600., until=lambda: "stand" in [w for _, w in self.handset.requests])
                if self.ended is None and self.posture is not None:
                    self.requests()
                    self.set_state("standing", "Beni is standing up")
                    if self.posture("STAND"):
                        self.sat = False
                continue
            self.segment()

    def segment(self):
        start = self.clock()
        try:
            robot = self.open_robot(self.failures)
        except (OSError, ValueError) as exc:
            self.refused(start, f"No route to Beni: {exc}")
            return
        reason = None
        try:
            self.runner = self.make_segment(robot)
            self.set_state("connecting", "Opening Beni's owner session")
            self.run_segment(robot, self.runner, self.watch_over)
            reason = self.runner.trial.reason or "sequence complete"
        except HeadsetStop as exc:
            reason = str(exc)
        except (OSError, Exception) as exc:     # a segment never ends the run by itself
            reason = str(exc) or type(exc).__name__
        finally:
            if self.voice is not None:
                self.voice.detach("Beni link down")
            closer = getattr(robot, "close", None)
            if closer is not None:
                try:
                    closer()
                except OSError:
                    pass
        end = self.clock()
        kind = classify(reason)
        self.segments.append([round(start, 3), round(end, 3), reason, kind])
        followed = self.runner is not None and getattr(self.runner.trial, "follow_at", None) is not None
        if kind in ("fault", "lost") and followed:
            self.carry = True
        elif kind in ("away", "sit", "folded"):
            self.carry = False
        if kind == "end":
            self.ended = reason
        elif kind == "fatal":
            self.ended = reason
            self.log(f"  Stopped: {reason}")
        elif kind in ("away", "sit"):
            self.failures = 0
            self.set_state("sitting", "Away 10 minutes: Beni sits down" if kind == "away" else "Beni sits down")
            if self.posture is not None and self.posture("SIT"):
                self.sat = True
            else:
                self.idle(self.retry)
        elif kind == "folded":
            self.failures = 0
            self.sat = True
        elif kind == "lost":
            if followed:
                self.failures = 0
                self.set_state("beniLost", f"Beni link lost ({reason}). Reconnecting every 2 s.")
            else:
                self.refused(start, reason)
                return
            self.idle(self.retry)
        else:
            self.failures = 0
            self.set_state("fault", f"Driving stopped: {reason}")
            self.idle(self.retry)

    def refused(self, at, reason):
        self.failures += 1
        self.refusals.append([round(at, 3), round(self.clock() - at, 3), reason])
        self.set_state("beniLost", f"Beni not answering ({reason}). Trying every 2 s.")
        self.idle(self.retry)

    def report(self):
        return dict(ended=self.ended, segments=self.segments, refusals=self.refusals[-500:],
                    refusal_count=len(self.refusals), states=self.states[-500:],
                    rejoins=[[round(t, 3), f"{p[0]}:{p[1]}"] for t, p in self.handset.rejoins],
                    voice=self.voice.report() if self.voice is not None else None)


# ---- the Mac's FPV run ----------------------------------------------------------------------

FORWARD_SEEN, BACK_SEEN, TURN_SEEN, SEEN_FOR = 300, -150, 150, 1.0


def held_for(log, test, seconds=SEEN_FOR):
    """True when test(entry) held without a break for seconds in the drive log."""
    since = None
    for entry in log:
        if test(entry):
            since = entry[0] if since is None else since
            if entry[0] - since >= seconds:
                return True
        else:
            since = None
    return False


def checklist(report, drive_log):
    """What this run actually exercised, each "seen" only past a meaningful level: forward
    ch0 >= +300, back <= -150, a turn |ch1| >= 150, each for a second; Listen with Beni's
    sound arriving; talk with headset microphone frames arriving (and, in PRACTICE, decoded)."""
    sup = report.get("supervisor") or {}
    voice = sup.get("voice") or {}
    counts = voice.get("counts") or {}
    headset = (report.get("view") or {}).get("headset") or {}
    events = [e[1] for e in report.get("events_ms") or []]

    def turning(side):
        def test(e):
            cmd = e[2]
            if not e[1] or abs(e[1][1]) < TURN_SEEN or not cmd or cmd[0] != "mm":
                return False
            return (cmd[1] - cmd[2] > 0) == (side == "right")
        return test
    practice_talk = voice.get("practice_talk") or {}
    talk_in = counts.get("talk_in", 0)
    seen = dict(
        joined=bool(sup.get("rejoins")),
        picture=(headset.get("pictures_shown") or 0) > 0,
        look="following" in events,
        forward=held_for(drive_log, lambda e: e[1] and e[1][0] >= FORWARD_SEEN),
        backward=held_for(drive_log, lambda e: e[1] and e[1][0] <= BACK_SEEN),
        turn_left=held_for(drive_log, turning("left")),
        turn_right=held_for(drive_log, turning("right")),
        listen=counts.get("heard", 0) > 0,
        talk=talk_in > 0 and (not practice_talk or practice_talk.get("talk_frames_decoded", 0) > 0),
        stop=report.get("result") == "Stopped by headset")
    return dict(seen=seen, talk_frames=talk_in,
                talk_with_sound=practice_talk.get("talk_frames_with_sound"),
                levels=dict(forward_counts=FORWARD_SEEN, back_counts=BACK_SEEN,
                            turn_counts=TURN_SEEN, seconds=SEEN_FOR))


def checklist_line(check):
    return "Checklist: " + "  ".join(f"{k.replace('_', ' ')} {'seen' if v else 'not seen'}"
                                     for k, v in check["seen"].items())


def private_peer(ip, own):
    from .fpv_practice import plain, private
    return private(ip) and plain(ip) != own


def head_socket(port):
    """The headset socket: IPv6 and IPv4 on one port (a headset may reach the Mac by either),
    else IPv4 alone where the Mac has no IPv6."""
    import socket
    try:
        sock = socket.socket(socket.AF_INET6, socket.SOCK_DGRAM)
    except OSError:
        sock = None
    if sock is not None:
        try:
            sock.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
            sock.bind(("::", port))
            return sock
        except OSError:
            sock.close()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    return sock


def run_supervised(folder, view, pair, answer, clock=time.monotonic, keys=sys.stdin, port=None,
                   away=AWAY, retry=RETRY, accept=None, advertise=True, started=None, voice_kw=None):
    """FPV (and PRACTICE) under the supervisor. pair: the provisioned base key."""
    import contextlib
    import json
    import math
    import os
    import secrets
    import socket

    from . import paired, paired_runtime, pilot
    from . import standing_follow as follow
    from .standing_fpv import FpvHeadset
    from .standing_nod import Watch

    long, lead, gain = view.parse(answer if answer is not None else input(view.question))
    print(f"Head prediction {lead} s, gain {gain}. " + view.settings())
    practice = getattr(view, "practice", False)
    runtime = paired_runtime.load()
    follow.words(runtime[1], follow.FOLLOW_STEPS)
    if getattr(view, "audit", None):
        view.audit(runtime[1])        # every word, each gear's, before anything is sent
    identity = None if practice else paired.load_pair(pilot.PROFILE)
    handset = FpvHeadset(secrets.token_bytes(32), base=pair)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    address = {"now": None}

    def open_robot(failures):
        if practice:
            return None
        where = pilot.beni_address(failures)
        source = pilot.route_source(where, 9007)
        robot = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            robot.bind((source, 0))
            robot.connect((where, 9007))
            robot.setblocking(False)
        except OSError:
            robot.close()
            raise
        address["now"] = where
        return robot

    def make_segment(robot):
        trial = view.make_trial(lead, gain)
        trial.follow = math.inf               # the run ends only on Stop or Return
        trial.silent = math.inf               # a quiet headset: wheels 0, look held; AWAY sits
        trial.disarm_ends = False             # the app reopened: hold until Begin, Beni stays up
        for word in handset.settings.values():   # the app's travel and curve, kept across segments
            trial.pose(None, word, clock())
        last = sup.segments[-1] if sup is not None and sup.segments else None
        from .standing_fpv import TILT_FAULTS
        trial.steady_first = bool(last and last[3] == "fault" and any(w in last[2] for w in TILT_FAULTS))
        watch = Watch()
        send = robot.send if robot is not None else (lambda data: None)
        return view.runner(handset, trial, watch, head,
                           lambda: view.link(send, identity, watch, runtime))

    count = {"n": 0}

    def run_segment(robot, runner, watch_over):
        count["n"] += 1
        try:
            follow.session(head, robot, runner, clock=clock, keys=keys,
                           accept=accept or private_peer, line=getattr(view, "line", None), farewell=False,
                           setup=math.inf, watch_over=watch_over)
        finally:
            trial = runner.trial
            if trial.follow_at is not None and address["now"]:
                pilot.remember(address["now"])
            save(runner, count["n"])

    def save(runner, n):
        trial, watch = runner.trial, runner.watch
        report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                      scope=view.scope, segment=n, result=trial.reason or "sequence complete",
                      supervisor=sup.report(), events_ms=trial.events)
        try:
            report.update(follow.analyse(watch, trial))
        except Exception as exc:
            report["analyse_error"] = type(exc).__name__
        try:
            report.update(view.report(runner, watch, trial))
        except Exception as exc:
            report["view_report_error"] = type(exc).__name__
        loop = getattr(runner, "loop_stats", None)
        if loop is not None:
            report["loop"] = loop.report()
        report["late_robot_packets"] = [[round(t, 3), ms] for t, ms in getattr(trial, "late_packets", [])]
        try:
            report["checklist"] = checklist(report, getattr(trial, "drive_log", []))
            print("  " + checklist_line(report["checklist"]))
        except Exception as exc:
            report["checklist_error"] = type(exc).__name__
        path = folder / f"{view.prefix}{stamp}-s{n}.json"
        try:
            with open(path, "x", opener=lambda p, f: os.open(p, f, 0o600)) as out:
                json.dump(report, out, allow_nan=False, default=str)
        except (OSError, ValueError) as exc:
            print(f"  Segment {n} report not saved: {type(exc).__name__}")

    def posture(goal):
        if practice:
            print(f"  PRACTICE: the stand-in Beni would {goal.lower()} now.")
            return True
        from . import standing_posture
        try:
            return bool(standing_posture.run(folder, goal, ensure=goal == "STAND"))
        except Exception as exc:
            print(f"  {goal} did not run: {exc}")
            return False

    with head_socket(follow.PORT if port is None else port) as head, contextlib.ExitStack() as stack:
        head.setblocking(False)
        if advertise:
            advert = Advertiser(head.getsockname()[1])
            stack.callback(advert.close)
        try:
            own = pilot.route_source("8.8.8.8", 53)
        except OSError:
            own = None
        print(f"\nOpen BecomeBeni on the Vision Pro: it finds this Mac by itself"
              + (f" (or type {own})." if own else "."))
        print("The run ends only on Stop in the headset or Return here.")
        from . import fpv_voice

        def send_voice(packet, peer):
            head.sendto(packet, peer)

        from .fpv_clean import CAPTURE_NAME
        capture = Path(folder) / CAPTURE_NAME

        def make_voice(link):
            if practice:
                return fpv_voice.PracticeVoice(capture=capture)
            return fpv_voice.OwnerVoice(link, runtime[1])
        voice = fpv_voice.FpvVoice(handset, send_voice, clock=clock,
                                   noise=getattr(view, "opts", {}).get("noise"),
                                   capture=None if practice else capture, **(voice_kw or {}))
        stack.callback(voice.close)
        view.voice_line = voice.console_line          # mic and talk in the once-a-second line
        sup = Supervisor(head, handset, make_segment, open_robot, run_segment, posture,
                         clock=clock, keys=keys, away=away, retry=retry, voice=voice,
                         make_voice=make_voice)
        sup.mode = "practice" if practice else "beni"
        sup.options["walls"] = int(bool(getattr(view, "opts", {}).get("walls", True)))
        sup.speed_box = getattr(view, "speed_box", None)
        if started is not None:
            started(sup, head)
        try:
            sup.run()
        finally:
            if handset.peer is not None:
                for _ in range(3):
                    try:
                        head.sendto(handset.state("ended", sup.ended or ""), handset.peer)
                        head.sendto(handset.ask("halt", clock()), handset.peer)
                    except OSError:
                        pass
            print()
            print("Result:", sup.ended)
            print(f"Segments {len(sup.segments)}, owner-session refusals {len(sup.refusals)},"
                  f" headset rejoins {len(handset.rejoins)}.")
    return sup
