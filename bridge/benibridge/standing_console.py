"""One window for the Mac-only standing tests: SIT, STAND, TURN, TURN 1 and HOLD, as often as wanted.

SIT or STAND can be typed at any time without closing the window. Each word runs the existing sequence unchanged
(standing_posture or standing_turn, with all their guards, stops, reports and abort folding),
which opens and fully closes its own robot link. Then the prompt comes back. Return alone or
QUIT exits. Each run's console output goes to last-run.txt, ending with RUN ENDED.
"""
from __future__ import annotations

import signal
import sys
from pathlib import Path

from . import standing_follow as follow, standing_posture as posture, standing_turn as turn

WORDS = {"SIT": ("posture", "SIT"), "STAND": ("posture", "STAND"),
         "TURN": ("turn", 2), "TURN 2": ("turn", 2), "TURN 1": ("turn", 1), "HOLD": ("hold", 2),
         "DRIVE": ("drive", None), "FPV": ("fpv", "FPV"), "HEADDRIVE2": ("fpv", "FPV"),
         "FORWARD": ("forward", None), "FORWARD 2": ("forward", None), "CALIBRATE": ("calibrate", None),
         "SILENCE": ("silence", None)}
HEADSET = ("HEADLOOK", "HEADVIEW", "HEADNOD")   # typed with their own options, e.g. HEADLOOK SLEW=4
PROMPT = ("\nType FPV to look and drive (or PRACTICE, CALIBRATE, FORWARD, SIT, STAND, TURN, TURN 1, HOLD,"
          " DRIVE, HEADLOOK, HEADDRIVE; Return or QUIT to close) > ")


def practice_run(folder, answer="PRACTICE"):
    from . import fpv_practice
    rest = [w for w in answer.split() if w not in ("PRACTICE", "FPV")]
    return fpv_practice.run(folder, " ".join(["FPV", "PRACTICE", *rest]))


def forward_run(folder, _=None):
    from . import standing_forward
    return standing_forward.run(folder)


def silence_run(folder, _=None):
    from . import standing_silence
    return standing_silence.run(folder)


def calibrate_run(folder, _=None, turn_run=None, forward=None):
    """CALIBRATE: TURN 1 in each gear (Standard, Soft, Sport; the gimbal heading fills blurred
    pictures), then FORWARD 2. Each run takes a standing Beni and lets go at its end. Sport
    unlocks in FPV once TURN 1 wrote Sport's curve and FORWARD 2 showed Sport driving."""
    turn_run = turn_run or turn.run
    for gear in (1, 0, 2):
        print(f"\nCALIBRATE: TURN 1 in {('Soft', 'Standard', 'Sport')[gear]}")
        turn_run(folder, 1, shape="TURN1", gear=gear, answer="CALIBRATE")
    print("\nCALIBRATE: FORWARD 2")
    return (forward or forward_run)(folder)


def fpv_run(folder, answer):
    from . import standing_fpv
    return standing_fpv.run(folder, answer)


def headdrive_run(folder, answer):
    from . import standing_headdrive
    return standing_headdrive.run(folder, answer)


def drive_run(folder):
    from . import standing_drive
    return standing_drive.run(folder)


def headset_run(folder, answer):
    """One headset run with the line as typed. Each binds and frees the headset port itself."""
    word = answer.split()[0]
    if word == "HEADNOD":
        return follow.run(folder, None, answer)
    if word == "HEADVIEW":
        from .standing_view import View
        return follow.run(folder, View(folder), answer)
    from .standing_look import LookView
    return follow.run(folder, LookView(folder), answer)


class Tee:
    """Console output also written to one run's log."""

    def __init__(self, stream, log):
        self.stream, self.log = stream, log

    def write(self, text):
        self.stream.write(text)
        self.log.write(text)
        return len(text)

    def flush(self):
        self.stream.flush()
        self.log.flush()


def choose(answer):
    """(kind, argument), None to close, or False for an unknown word."""
    words = " ".join(answer.strip().upper().split())
    if words in ("", "QUIT"):
        return None
    if words.split()[0] in HEADSET:
        return ("headset", words)
    if words.split()[0] == "HEADDRIVE":
        return ("headdrive", words)
    if words.split()[0] == "PRACTICE" or words.split()[:2] == ["FPV", "PRACTICE"]:
        return ("practice", words)
    if words.split()[0] == "FPV":
        return ("fpv", words)
    return WORDS.get(words, False)


def run_one(kind, argument, folder, runners=None):
    """One sequence exactly as its own launcher runs it. Never raises."""
    runners = runners or dict(posture=posture.run, turn=turn.run,
                              hold=lambda folder, channel: turn.run(folder, channel, shape="HOLD"),
                              headset=headset_run, drive=lambda folder, _: drive_run(folder),
                              headdrive=headdrive_run, fpv=fpv_run, forward=forward_run,
                              practice=practice_run, calibrate=calibrate_run, silence=silence_run)
    try:
        return runners[kind](folder, argument)
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (posture.Stop, turn.Stop, follow.Stop, follow.HeadsetStop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)


def console(folder, read=input, runners=None, log_name="last-run.txt"):
    print("Beni   •   Stand, sit, look and drive from the Mac   •   Supervised tests")
    print("FPV: look around and drive from Beni Nod on the Vision Pro. Stands Beni up first if needed.")
    print("  GEAR=SOFT|STANDARD|SPORT (Standard unless typed; Sport after CALIBRATE),")
    print("  TRAVEL=20 (cm of push for full speed), CURVE=2, RATE=30, DIM=OFF|SEMI|DARK.")
    print("PRACTICE: the same FPV with a stand-in Beni, on any Wi-Fi. Nothing goes to a robot.")
    print("CALIBRATE: TURN 1 in each gear, then FORWARD 2. About eight minutes, 1.5 m clear all round.")
    print("FORWARD: FORWARD 2 alone: tilt, gear and where each direction starts. Optional.")
    print("SILENCE: the Mac goes quiet mid-push, as a headset taken off would: does Beni stop by itself?")
    print("Close Pilot fully and keep the phone in your hand. Only the Mac on Beni Wi-Fi.")
    print("SIT folds a standing Beni. STAND stands a folded Beni (1 m clear, cable unplugged).")
    print("TURN nudges a standing Beni left and right on ch2, TURN 1 on ch1.")
    print("HOLD holds each ch2 request 2 s: does the head stay turned, or keep turning?")
    print("DRIVE: short pushes forward and back on ch0. Keep 1.5 m clear in front and behind.")
    print("HEADLOOK, HEADVIEW, HEADNOD: the headset tests (open Beni Nod on the Vision Pro).")
    print("HEADDRIVE: drive with your hands in BecomeBeni (Tank). Needs a DRIVE run first.")
    print("During any run, Return stops it safely. The window stays open afterwards.")
    runs = 0
    while True:
        try:
            answer = read(PROMPT)
        except (KeyboardInterrupt, EOFError):
            print()
            break
        chosen = choose(answer)
        if chosen is None:
            break
        if chosen is False:
            print("Not a word this window takes. Type FPV, PRACTICE, CALIBRATE, FORWARD, SIT, STAND, TURN,"
                  " TURN 1, HOLD, DRIVE, HEADLOOK, HEADVIEW, HEADNOD or HEADDRIVE.")
            continue
        runs += 1
        kind, argument = chosen
        with open(folder / log_name, "w") as log:
            out, err = sys.stdout, sys.stderr
            sys.stdout, sys.stderr = Tee(out, log), Tee(err, log)
            try:
                print(f"Run {runs}: {' '.join(answer.strip().upper().split())}")
                run_one(kind, argument, folder, runners)
            finally:
                sys.stdout.flush()
                sys.stdout, sys.stderr = out, err
            log.write("RUN ENDED\n")
    print("Closed. Rejoin normal Wi-Fi when finished.")
    return runs


FPV_WORDS = ("FPV", "PRACTICE", "STAND", "SIT", "CALIBRATE", "SILENCE")
FPV_PROMPT = "\nReturn starts FPV (or type PRACTICE, STAND, SIT, CALIBRATE, SILENCE; QUIT to close) > "


def fpv_choose(answer):
    """BecomeBeni's window: Return alone is FPV. (kind, argument), None to close, False if unknown."""
    words = " ".join(answer.strip().upper().split())
    if words == "":
        return ("fpv", "FPV")
    if words == "QUIT":
        return None
    if words.split()[0] not in FPV_WORDS:
        return False
    return choose(words)


PRACTICE_REQUEST = b"pan2 practice "


class PracticeRequests:
    """At the word prompt only: the headset's signed "pan2 practice <nonce>" (its Practice
    button) chooses PRACTICE, as if typed. Nothing else is read or answered, the socket is closed
    before any run binds the port, and it can never choose FPV, so a real Beni run still needs
    Return here."""

    def __init__(self, base, port=47818):
        from .fpv_supervisor import head_socket
        self.base, self.seen = base, set()
        self.sock = head_socket(port)

    def accepts(self, data):
        import hmac
        import re
        if not 32 < len(data) <= 120 or not data.startswith(PRACTICE_REQUEST):
            return False
        body = data[:-32]
        if not hmac.compare_digest(data[-32:], hmac.digest(self.base, body, "sha256")):
            return False
        nonce = body[len(PRACTICE_REQUEST):].decode("ascii", "replace")
        if not re.fullmatch(r"[0-9a-f]{32}", nonce) or nonce in self.seen:
            return False
        self.seen.add(nonce)
        return True

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


def read_or_headset(prompt, requests, stdin=None, select_=None):
    """A word typed here, or "PRACTICE" from the headset's Practice button."""
    import select as _select
    stdin = stdin or sys.stdin
    select_ = select_ or _select.select
    print(prompt, end="", flush=True)
    try:
        while True:
            ready, _, _ = select_([stdin, requests.sock], [], [], .5)
            if stdin in ready:
                line = stdin.readline()
                if line == "":
                    raise EOFError
                return line.rstrip("\n")
            if requests.sock in ready:
                try:
                    data, _ = requests.sock.recvfrom(256)
                except OSError:
                    continue
                if requests.accepts(data):
                    print("PRACTICE   (chosen on the headset)")
                    return "PRACTICE"
    finally:
        requests.close()


def practice_requests():
    """The headset's Practice button, when this Mac has the pairing key; else None."""
    from .pan_key import load_key
    try:
        return PracticeRequests(load_key())
    except (OSError, ValueError):
        return None


def ended_by_headset(result):
    """True when a practice run ended from the headset (or Beni's side), not by Return here."""
    ended = getattr(result, "ended", None)
    return ended is not None and ended != "Stopped in Terminal"


def fpv_console(folder, read=input, runners=None, log_name="last-run.txt", requests=None):
    """The one BecomeBeni window ("BecomeBeni.command"): FPV, PRACTICE, STAND, SIT, CALIBRATE, QUIT."""
    print("BecomeBeni   •   Look around and drive Beni from the Vision Pro")
    print("FPV: open BecomeBeni on the Vision Pro; it finds this Mac by itself. Stands Beni up if needed.")
    print("  The run ends only on Stop in the headset or Return here. Lapses reconnect by themselves.")
    print("PRACTICE: the same FPV with a stand-in Beni, on any Wi-Fi. Nothing goes to a robot.")
    print("  Or choose Practice in the headset. Stop there starts the next practice by itself.")
    print("STAND / SIT: stand a folded Beni (1 m clear) or fold a standing one.")
    print("CALIBRATE: turn and forward checks in each gear (about eight minutes, 1.5 m clear).")
    print("Close Pilot fully and keep the phone in your hand.")
    if runners is None:
        from . import fpv_install
        fpv_install.refresh_in_background()   # the headset learns this Mac's current addresses
    runs = 0
    again = None                      # PRACTICE again after a practice the headset stopped
    while True:
        if again:
            answer, again = again, None
            print("\nPractice again: Start FPV in the headset joins this one."
                  " Return here (or QUIT at the prompt) to stop practising.")
        else:
            try:
                live = requests() if callable(requests) else None
                answer = read_or_headset(FPV_PROMPT, live) if live is not None else read(FPV_PROMPT)
            except (KeyboardInterrupt, EOFError):
                print()
                break
        chosen = fpv_choose(answer)
        if chosen is None:
            break
        if chosen is False:
            print("Not a word this window takes. Return for FPV, or PRACTICE, STAND, SIT, CALIBRATE, QUIT.")
            continue
        runs += 1
        kind, argument = chosen
        with open(folder / log_name, "w") as log:
            out, err = sys.stdout, sys.stderr
            sys.stdout, sys.stderr = Tee(out, log), Tee(err, log)
            try:
                print(f"Run {runs}: {argument if kind == 'fpv' else ' '.join(answer.strip().upper().split())}")
                result = run_one(kind, argument, folder, runners)
                if kind == "practice" and ended_by_headset(result):
                    again = answer
            finally:
                sys.stdout.flush()
                sys.stdout, sys.stderr = out, err
            log.write("RUN ENDED\n")
    print("Closed.")
    return runs


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if len(sys.argv) > 2 and sys.argv[2] == "--fpv":
        fpv_console(Path(sys.argv[1]), requests=practice_requests)
    else:
        console(Path(sys.argv[1]))
