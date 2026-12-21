"""Beni noise: takes the fan out of what Beni hears, on the Mac, before it goes to the headset.

Each Opus frame from Beni goes through beni-clean (voice/BeniClean.swift: Apple's Opus codec and
Apple's voice isolation, no other code) and comes back cleaned. Strictly fail-open: with the helper
missing, dead or slow (a frame not back within WAIT), the original frame goes to the headset and
the helper restarts in the background. Nothing here runs on the drive loop's time: the helper's
pipes are written and read by two threads, and the loop only collects frames that are late.

Levels: off (the original frames, nothing decoded), low (85% cleaned, the default), high (100%).
The level is remembered on this Mac between runs; NOISE=OFF|LOW|HIGH at the console sets it.

The latest live run's heard audio is kept (overwritten each run, up to 10 minutes) for PRACTICE
and for the offline tool:  python -m benibridge.fpv_clean [capture] [--level high]
prints the noise floor before and after and writes before/after WAV files beside the capture."""
import json
import queue
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "voice" / "BeniClean.swift"
HELPER = ROOT / ".build" / "beni-clean"
SETTINGS = Path.home() / "Library" / "Application Support" / "Beni" / "fpv-settings.json"
CAPTURE_NAME = "beni-heard-latest.opusraw"
CAPTURE_FRAMES = 30_000                  # 10 minutes of 20 ms frames
LEVELS = ("off", "low", "high")
WET = {"low": 85, "high": 100}            # % of the cleaned sound (owner's run of 21 December:
                                          # Low at 60% only took the fan down 8 dB)
DEFAULT = "low"
WAIT = .06                               # a frame not back by then goes out as it came
RESTART_AFTER = 8                        # this many late frames in a row: restart the helper
RESTART_GAP = 2.                         # at most one start every 2 s
TAIL = struct.Struct(">fff")             # dBFS before, dBFS after, ms in the helper


def build(source=SOURCE, target=HELPER, timeout=240):
    """The helper, compiled when missing or older than its source. None if it cannot be built."""
    try:
        if target.exists() and target.stat().st_mtime >= source.stat().st_mtime:
            return target
        target.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["swiftc", "-O", str(source), "-o", str(target)], check=True, timeout=timeout,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return target
    except (OSError, subprocess.SubprocessError):
        return None


def remembered(path=None, key="noise", choices=LEVELS, default=DEFAULT):
    """A setting kept on this Mac between runs (Beni noise, top speed)."""
    try:
        value = json.loads((path or SETTINGS).read_text()).get(key)
        return value if value in choices else default
    except (OSError, ValueError, AttributeError):
        return default


def remember(level, path=None, key="noise"):
    path = path or SETTINGS
    try:
        try:
            data = json.loads(path.read_text())
            data = data if isinstance(data, dict) else {}
        except (OSError, ValueError):
            data = {}
        data[key] = level
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))
    except OSError:
        pass


def spawn_helper():
    helper = build()
    if helper is None:
        raise OSError("beni-clean could not be built")
    return subprocess.Popen([str(helper)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.DEVNULL, bufsize=0)


def median(xs):
    xs = sorted(xs)
    return round(xs[len(xs)//2], 1) if xs else None


class Cleaner:
    """deliver(opus) sends one frame to the headset; it is called from the helper's reader thread
    for cleaned frames and from expire() (the run's loop) for frames that go out as they came."""

    def __init__(self, deliver, level=DEFAULT, clock=time.monotonic, spawn=None, wait=WAIT):
        self.deliver = deliver
        self.level = level if level in LEVELS else DEFAULT
        self.clock = clock
        self.spawn = spawn or (lambda: spawn_helper())
        self.wait = wait
        self.next_start = 0.
        self.lock = threading.Lock()
        self.proc = None
        self.generation = 0
        self.inbox = None
        self.pending = {}                # seq -> (Mac time in, original opus)
        self.written = deque()           # seqs written to the helper, in order
        self.seq = 0
        self.late_in_row = 0
        self.starting = False
        self.dead = None                 # why the helper is not running
        self.counts = dict(frames_in=0, cleaned=0, fail_open=0, not_cleanable=0, late_replies=0,
                           restarts=0, raw=0)
        self.second = self._blank()
        self.seconds = []                # one row a second: the report's noise table
        self.second_at = None

    @staticmethod
    def _blank():
        return dict(frames_in=0, frames_out=0, cleaned=0, fail_open=0, ms=[], before=[], after=[], trip=[])

    # ---- the helper -------------------------------------------------------------------------
    def start(self):
        """Start the helper in the background (never blocks the loop: building can take a while)."""
        now = self.clock()
        with self.lock:
            if self.starting or self.level == "off" or now < self.next_start:
                return
            self.starting = True
            self.next_start = now + RESTART_GAP
        threading.Thread(target=self._start, daemon=True).start()

    def _start(self):
        try:
            proc = self.spawn()
        except Exception as exc:
            with self.lock:
                self.starting, self.dead = False, f"{type(exc).__name__}: {exc}"[:120]
            return
        with self.lock:
            old, self.proc = self.proc, proc
            self.generation += 1
            gen = self.generation
            self.inbox = queue.Queue(maxsize=50)
            self.written.clear()
            self.starting, self.dead, self.late_in_row = False, None, 0
            inbox = self.inbox
        self._kill(old)
        threading.Thread(target=self._writer, args=(proc, inbox, gen), daemon=True).start()
        threading.Thread(target=self._reader, args=(proc, gen), daemon=True).start()

    @staticmethod
    def _kill(proc):
        if proc is None:
            return
        try:
            proc.kill()
            proc.wait(2)
        except Exception:
            pass

    def _died(self, gen, why):
        with self.lock:
            if gen != self.generation:
                return
            self.proc, self.dead = None, why
            self.written.clear()

    def _writer(self, proc, inbox, gen):
        while True:
            item = inbox.get()
            if item is None:
                return
            seq, level, opus = item
            with self.lock:
                if gen != self.generation:
                    return
                self.written.append(seq)
            try:
                proc.stdin.write(bytes([level]) + struct.pack(">H", len(opus)) + opus)
            except (OSError, ValueError):
                self._died(gen, "helper input closed")
                return

    def _read(self, proc, n):
        out = b""
        while len(out) < n:
            chunk = proc.stdout.read(n - len(out))
            if not chunk:
                return None
            out += chunk
        return out

    def _reader(self, proc, gen):
        while True:
            head = self._read(proc, 2)
            length = struct.unpack(">H", head)[0] if head else None
            body = self._read(proc, length) if head and length else b""
            tail = self._read(proc, TAIL.size) if head is not None and body is not None else None
            if tail is None:
                self._died(gen, "helper stopped")
                return
            before, after, ms = TAIL.unpack(tail)
            now = self.clock()
            send = None
            with self.lock:
                if gen != self.generation or not self.written:
                    continue
                seq = self.written.popleft()
                entry = self.pending.pop(seq, None)
                if entry is None:
                    self.counts["late_replies"] += 1          # already went out as it came
                    continue
                self.late_in_row = 0
                s = self.second
                s["ms"].append(ms)
                s["trip"].append((now - entry[0])*1000)
                if body:
                    send = body
                    self.counts["cleaned"] += 1
                    s["cleaned"] += 1
                    s["before"].append(before)
                    s["after"].append(after)
                else:
                    send = entry[1]
                    self.counts["not_cleanable"] += 1
                s["frames_out"] += 1
            self._send(send)

    def _send(self, opus):
        try:
            self.deliver(opus)
        except Exception:
            pass

    # ---- the run ----------------------------------------------------------------------------
    def set_level(self, level):
        if level not in LEVELS or level == self.level:
            return False
        self.level = level
        if level == "off":
            self.stop()
        return True

    def heard(self, opus, now):
        """One frame from Beni. Goes out at once when off or the helper is not there."""
        with self.lock:
            self.counts["frames_in"] += 1
            self.second["frames_in"] += 1
            running = self.proc is not None and self.inbox is not None and self.level != "off"
            if running:
                self.seq += 1
                seq = self.seq
                try:
                    self.inbox.put_nowait((seq, 2 if self.level == "high" else 1, bytes(opus)))
                    self.pending[seq] = (now, bytes(opus))
                except queue.Full:
                    running = False
                    self.counts["fail_open"] += 1
                    self.second["fail_open"] += 1
            else:
                self.counts["raw"] += 1
            if not running:
                self.second["frames_out"] += 1
        if not running:
            self._send(bytes(opus))
            if self.level != "off" and self.proc is None and not self.starting:
                self.start()

    def expire(self, now):
        """Every loop: frames not back in time go out as they came; a stuck helper restarts."""
        late = []
        with self.lock:
            for seq, (at, opus) in list(self.pending.items()):
                if now - at > self.wait:
                    del self.pending[seq]
                    late.append(opus)
            if late:
                self.counts["fail_open"] += len(late)
                self.second["fail_open"] += len(late)
                self.second["frames_out"] += len(late)
                self.late_in_row += len(late)
            restart = (self.late_in_row >= RESTART_AFTER or (self.proc is None and self.dead)) \
                and not self.starting and self.level != "off" and now >= self.next_start
        for opus in late:
            self._send(opus)
        if restart:
            with self.lock:
                self.counts["restarts"] += 1
                self.late_in_row = 0
            self.start()
        self._tick(now)

    def _tick(self, now):
        if self.second_at is None:
            self.second_at = now
        if now - self.second_at < 1.:
            return
        with self.lock:
            s, self.second = self.second, self._blank()
        self.second_at = now
        if s["frames_in"] or s["frames_out"]:
            self.seconds.append(dict(t=round(now, 1), level=self.level, frames_in=s["frames_in"],
                                     frames_out=s["frames_out"], cleaned=s["cleaned"], fail_open=s["fail_open"],
                                     helper_ms=median(s["ms"]), trip_ms=median(s["trip"]),
                                     dbfs_before=median(s["before"]), dbfs_after=median(s["after"])))
            del self.seconds[:-3600]

    def stop(self):
        with self.lock:
            proc, self.proc = self.proc, None
            self.generation += 1
            inbox, self.inbox = self.inbox, None
            pending = [o for _, o in self.pending.values()]
            self.pending.clear()
            self.written.clear()
        if inbox is not None:
            try:
                inbox.put_nowait(None)
            except queue.Full:
                pass
        for opus in pending:
            self._send(opus)
        self._kill(proc)

    def line(self):
        last = self.seconds[-1] if self.seconds else None
        if self.level == "off":
            return "noise off"
        if last is None or last["dbfs_before"] is None:
            return f"noise {self.level}" + (" (helper starting)" if self.proc is None else "")
        return (f"noise {self.level} {last['cleaned']}/{last['frames_in']}"
                f" {last['dbfs_before']:+.0f}>{last['dbfs_after']:+.0f}dB"
                + (f" open {last['fail_open']}" if last["fail_open"] else ""))

    def report(self):
        return dict(level=self.level, counts=dict(self.counts), helper=self.dead or "running",
                    seconds=self.seconds[-600:])


# ---- the capture of the latest live run ----------------------------------------------------------
class Capture:
    """Beni's heard frames as they came: u16 length, Opus. Overwritten at each live run."""

    def __init__(self, path, limit=CAPTURE_FRAMES):
        self.path = Path(path)
        self.limit = limit
        self.frames = 0
        self.file = None

    def add(self, opus):
        if self.frames >= self.limit:
            return
        try:
            if self.file is None:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                self.file = open(self.path, "wb")
            self.file.write(struct.pack(">H", len(opus)) + bytes(opus))
            self.frames += 1
        except OSError:
            self.frames = self.limit

    def close(self):
        if self.file is not None:
            try:
                self.file.close()
            except OSError:
                pass
            self.file = None


def read_capture(path):
    data = Path(path).read_bytes()
    out, i = [], 0
    while i + 2 <= len(data):
        n = struct.unpack(">H", data[i:i+2])[0]
        if n == 0 or i + 2 + n > len(data):
            break
        out.append(data[i+2:i+2+n])
        i += 2 + n
    return out


# ---- the offline tool ----------------------------------------------------------------------------
def offline(capture, level="high"):
    frames = read_capture(capture)
    if not frames:
        raise SystemExit(f"No frames in {capture}")
    helper = build()
    if helper is None:
        raise SystemExit("beni-clean could not be built (swiftc missing?)")
    capture = Path(capture)
    before_wav = capture.with_name(capture.stem + "-before.wav")
    after_wav = capture.with_name(capture.stem + f"-after-{level}.wav")
    code = 2 if level == "high" else 1
    stream = b"".join(bytes([code]) + struct.pack(">H", len(f)) + f for f in frames)
    out = subprocess.run([str(helper), "--wav", str(before_wav), str(after_wav)], input=stream,
                         capture_output=True, timeout=600).stdout
    before, after, ms, i = [], [], [], 0
    while i + 2 <= len(out):
        n = struct.unpack(">H", out[i:i+2])[0]
        b, a, m = TAIL.unpack(out[i+2+n:i+2+n+TAIL.size])
        if n:
            before.append(b)
            after.append(a)
        ms.append(m)
        i += 2 + n + TAIL.size

    def floor(xs):                       # the quietest tenth: the fan between words
        xs = sorted(xs)
        return xs[len(xs)//10] if xs else None
    result = dict(frames=len(frames), cleaned=len(before), floor_before=floor(before), floor_after=floor(after),
                  median_before=median(before), median_after=median(after), helper_ms=median(ms),
                  before_wav=str(before_wav), after_wav=str(after_wav))
    return result


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    level = "high"
    if "--level" in argv:
        i = argv.index("--level")
        level = argv[i+1].lower()
        del argv[i:i+2]
    path = Path(argv[0]) if argv else ROOT / ".build" / "pitch-reports" / CAPTURE_NAME
    r = offline(path, level)
    print(f"{r['frames']} frames ({r['frames']*.02:.0f} s), {r['cleaned']} cleaned at {level}")
    print(f"noise floor before {r['floor_before']:.1f} dBFS, after {r['floor_after']:.1f} dBFS"
          f" (drop {r['floor_before'] - r['floor_after']:.1f} dB)")
    print(f"median level before {r['median_before']} dBFS, after {r['median_after']} dBFS;"
          f" helper {r['helper_ms']} ms a frame")
    print(f"before: {r['before_wav']}\nafter:  {r['after_wav']}")


if __name__ == "__main__":
    main()
