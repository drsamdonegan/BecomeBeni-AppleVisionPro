"""Camera pictures for the standing video check: raw recording, a decoder that never stops,
and the picture shift measured after the run.

The 17:29 run lost its decoder: pan_video.PanVideo raises "Monitor decoder backlog" at 12
pending pictures *before* resetting its partial frame, so the next segments were joined onto
a stale picture, the worker's strict HEVC decoder failed on it and exited ("Monitor decoder
stopped"), and every later picture raised again. PanVideo also JPEG-encodes every picture at
60 pictures/s. Folded LIVE treats either error as the end of the trial.

Here the live decoder only decodes and answers one byte per picture. If it falls behind it
drops whole pictures up to the next random-access picture, and if the worker exits it is
restarted at most once a second. Every complete access unit is also written to a raw file
with its Mac arrival time, so decoding and the shift measurement are repeated offline from
that file after the run, never in the control loop.
"""
from __future__ import annotations

import math
import os
import struct
import subprocess
import queue
import sys
import threading
import time
from collections import deque

from . import h265

RAW_HEADER = struct.Struct(">dI")      # Mac arrival time (s), length
REPLY = struct.Struct(">B")
MAX_PENDING = 30
MAX_UNIT = 1_000_000
WIDTH, HEIGHT = 384, 288
DECODED, SKIPPED, RESYNC, PICTURE = 1, 0, 2, 3   # PICTURE: decoded, then u32 length + JPEG
JPEG_PERIOD = .025            # every other picture of a 60/s stream: about 30 a second
JPEG_SCHEDULE = 1/30          # shift mode: one JPEG due every this, on average
JPEG_EARLY = .008             # a picture this close before the due time takes the slot
JPEG_QUALITY = 70
JPEG_LIMIT = 48*1100          # the headset accepts at most 48 fragments of 1100 bytes
# Shift mode (TURN): SHIFT is followed by dx, dy, expansion, quality against the last measured
# picture; REFERENCE means this picture starts a new chain (first picture, or after a resync).
SHIFT, REFERENCE = 4, 5
PICTURE_SHIFT = 6             # shift and JPEG mode: record (NaN: reference), u32 length + JPEG
SHIFT_RECORD = struct.Struct(">ffff")
SHIFT_PERIOD = .012           # every picture of a 60/s stream unless the worker falls behind


def key_unit(unit: bytes) -> bool:
    return any(h265.is_irap(h265.nal_type(n)) for n in h265.split_nals(unit))


class RawRecorder:
    """Every complete access unit with its Mac arrival time. Replayable offline."""

    def __init__(self, path):
        self.path = path
        self.file = open(path, "xb", opener=lambda n, f: os.open(n, f, 0o600))
        self.units = self.bytes = 0

    def write(self, arrived, unit):
        self.file.write(RAW_HEADER.pack(arrived, len(unit)) + unit)
        self.units += 1
        self.bytes += RAW_HEADER.size + len(unit)

    def close(self):
        if not self.file.closed:
            self.file.close()


def read_raw(path):
    with open(path, "rb") as f:
        while header := f.read(RAW_HEADER.size):
            arrived, length = RAW_HEADER.unpack(header)
            unit = f.read(length)
            if len(unit) != length:
                return
            yield arrived, unit


class Units:
    """Joins MORE segments into access units. A bad segment never leaves a partial unit."""

    def __init__(self, more):
        self.more = more
        self.parts = []
        self.first = None

    def add(self, data, flags, arrived):
        if not self.parts:
            self.first = arrived
        self.parts.append(bytes(data))
        if flags & self.more:
            if sum(map(len, self.parts)) > MAX_UNIT:
                self.parts = []
            return None
        unit, self.parts = b"".join(self.parts), []
        return self.first, unit


class LiveDecoder:
    """Counts decoded pictures live. Never raises into the control loop."""

    def __init__(self, log_path=None, spawn=None, clock=time.monotonic, jpeg=False, on_shift=None,
                 jpeg_rate=None):
        self.log_path = log_path
        self.jpeg = jpeg
        self.jpeg_rate = jpeg_rate    # pictures a second to the headset (None: 1/JPEG_SCHEDULE)
        self.on_shift = on_shift      # shift mode: called with (arrival, (dx, dy, expand, q) or None)
        self.newest = None            # (arrival, JPEG) of the newest picture, jpeg mode only
        self.spawn = spawn or self._spawn
        self.clock = clock
        self.counts = dict(sent=0, decoded=0, skipped=0, resyncs=0, dropped=0, drop_events=0,
                           restarts=0, peak_pending=0, jpegs=0, jpegs_replaced=0, shifts=0, breaks=0)
        self.events = []              # (Mac time, text), each change once
        self.decoded_at = []
        self.pending = deque()
        self.dropping = False
        self.proc = None
        self.last_start = None
        self.out = bytearray()
        self._start()

    def _spawn(self):
        log = open(self.log_path, "ab") if self.log_path else subprocess.DEVNULL
        try:
            args = ([sys.executable, "-B", "-m", "benibridge.video_measure"] + (["--jpeg"] if self.jpeg else [])
                    + (["--shift"] if self.on_shift else [])
                    + ([f"--rate={int(self.jpeg_rate)}"] if self.jpeg and self.jpeg_rate else []))
            return subprocess.Popen(args,
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)
        finally:
            if log is not subprocess.DEVNULL:
                log.close()

    def _start(self):
        self.last_start = self.clock()
        self.proc = self.spawn()
        os.set_blocking(self.proc.stdout.fileno(), False)
        # A writer thread does the blocking pipe writes, so the loop never waits on the worker.
        self.queue = queue.Queue()
        proc, jobs = self.proc, self.queue

        def write():
            while (item := jobs.get()) is not None:
                try:
                    proc.stdin.write(item)
                    proc.stdin.flush()
                except (BrokenPipeError, OSError, ValueError):
                    return
        threading.Thread(target=write, daemon=True).start()
        self.pending.clear()
        self.out.clear()
        self.dropping = True          # a fresh decoder starts at a key picture
        self._break(self.clock())

    def _break(self, now):
        """The chain of picture shifts is interrupted: whatever moved meanwhile is unknown."""
        if self.on_shift is not None:
            self.counts["breaks"] += 1
            self.on_shift(now, None)

    def note(self, now, text):
        if not self.events or self.events[-1][1] != text:
            self.events.append((round(now, 3), text))

    def _alive(self, now):
        if self.proc.poll() is None:
            return True
        if now - self.last_start >= 1.0:
            self.queue.put(None)
            self.counts["restarts"] += 1
            self.note(now, f"decoder exited ({self.proc.returncode}), restarted")
            self._start()
            return True
        return False

    def feed(self, arrived, unit):
        now = self.clock()
        if not self._alive(now):
            self.counts["dropped"] += 1
            return
        key = key_unit(unit)
        if len(self.pending) >= MAX_PENDING and not self.dropping:
            self.dropping = True
            self.counts["drop_events"] += 1
            self.note(now, "decoder behind, dropping to the next key picture")
            self._break(now)
        if self.dropping:
            if not key or len(self.pending) >= MAX_PENDING:
                self.counts["dropped"] += 1
                return
            self.dropping = False
        self.queue.put(struct.pack(">I", len(unit)) + unit)
        self.pending.append(arrived)
        self.counts["sent"] += 1
        self.counts["peak_pending"] = max(self.counts["peak_pending"], len(self.pending))

    def poll(self):
        now = self.clock()
        if not self._alive(now):
            return
        try:
            data = self.proc.stdout.read(4096)
        except (BlockingIOError, OSError):
            data = None
        if data:
            self.out.extend(data)
        while self.out and self.pending:
            code = self.out[0]
            jpeg = None
            if code == SHIFT:
                if len(self.out) < 1 + SHIFT_RECORD.size:
                    break
                record = SHIFT_RECORD.unpack(bytes(self.out[1:1+SHIFT_RECORD.size]))
                del self.out[:1+SHIFT_RECORD.size]
                arrived = self.pending.popleft()
                self.counts["decoded"] += 1
                self.decoded_at.append(now)
                if self.on_shift is not None and all(map(math.isfinite, record)):
                    self.counts["shifts"] += 1
                    self.on_shift(arrived, record)
                elif self.on_shift is not None:
                    self._break(arrived)
                continue
            if code == PICTURE_SHIFT:
                head = 1 + SHIFT_RECORD.size
                if len(self.out) < head + 4:
                    break
                length, = struct.unpack(">I", self.out[head:head+4])
                if length > JPEG_LIMIT*2:
                    self.note(now, "bad picture length, worker restarted")
                    self.proc.kill()
                    return
                if len(self.out) < head + 4 + length:
                    break
                record = SHIFT_RECORD.unpack(bytes(self.out[1:head]))
                jpeg = bytes(self.out[head+4:head+4+length])
                del self.out[:head+4+length]
                arrived = self.pending.popleft()
                self.counts["decoded"] += 1
                self.decoded_at.append(now)
                result = None
                if self.on_shift is not None and all(map(math.isfinite, record)):
                    self.counts["shifts"] += 1
                    result = self.on_shift(arrived, record)
                elif self.on_shift is not None:
                    self.counts["breaks"] += 1
                    result = self.on_shift(arrived, None)
                self.counts["jpegs"] += 1
                if self.newest is not None:
                    self.counts["jpegs_replaced"] += 1
                # The picture with what on_shift answered for it (Beni Look: its yaw).
                self.newest = (arrived, jpeg, result)
                continue
            if code == REFERENCE:
                del self.out[:1]
                arrived = self.pending.popleft()
                self.counts["decoded"] += 1
                self.decoded_at.append(now)
                self._break(arrived)
                continue
            if code == PICTURE:
                if len(self.out) < 5:
                    break
                length, = struct.unpack(">I", self.out[1:5])
                if length > JPEG_LIMIT*2:
                    self.note(now, "bad picture length, worker restarted")
                    self.proc.kill()
                    return
                if len(self.out) < 5 + length:
                    break
                jpeg = bytes(self.out[5:5+length])
                del self.out[:5+length]
            else:
                del self.out[:1]
            arrived = self.pending.popleft()
            if jpeg is not None:
                self.counts["decoded"] += 1
                self.decoded_at.append(now)
                self.counts["jpegs"] += 1
                if self.newest is not None:
                    self.counts["jpegs_replaced"] += 1
                self.newest = (arrived, jpeg)
            elif code == DECODED:
                self.counts["decoded"] += 1
                self.decoded_at.append(now)
            elif code == RESYNC:
                self.counts["resyncs"] += 1
                self.note(now, "decode error, waiting for a key picture")
                self._break(arrived)
            else:
                self.counts["skipped"] += 1

    def close(self):
        self.queue.put(None)
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def encode_jpeg(frame, quality=JPEG_QUALITY):
    """Colour 384x288 JPEG of a decoded frame."""
    import io as _io

    image = frame.reformat(width=WIDTH, height=HEIGHT, format="rgb24").to_image()
    out = _io.BytesIO()
    image.save(out, "JPEG", quality=quality)
    data = out.getvalue()
    if len(data) > JPEG_LIMIT:
        out = _io.BytesIO()
        image.save(out, "JPEG", quality=40)
        data = out.getvalue()
    return data if len(data) <= JPEG_LIMIT else None


def _read_exact(source, n):
    data = b""
    while len(data) < n:
        part = source.read(n - len(data))
        if not part:
            return data
        data += part
    return data


def _worker(source, output, jpeg=False, waiting=lambda: False, clock=time.monotonic, shift=False,
            schedule=None):
    """Decode and answer one reply per unit. Errors resync at the next key picture.

    With jpeg, the newest decoded picture becomes a colour JPEG at most every JPEG_PERIOD,
    and only when no further unit is already waiting, so output is never queued behind input.
    """
    import av

    schedule = schedule or JPEG_SCHEDULE
    decoder = av.CodecContext.create("hevc", "r")
    decoder.thread_count = 2
    headers = h265.StreamHeaders()
    synced = False
    last_jpeg = last_shift = -1.
    jpeg_due = -1.                # paced on average, not by gap: Beni's pictures arrive in bunches
    halves = HalfShift() if shift else None
    while header := _read_exact(source, 4):
        if len(header) != 4:
            return
        length, = struct.unpack(">I", header)
        unit = _read_exact(source, length)
        if len(unit) != length:
            return
        sample, key = headers.receive(unit)
        if not sample or (not synced and not key):
            output.write(REPLY.pack(SKIPPED))
            output.flush()
            continue
        try:
            frames = decoder.decode(av.Packet(sample))
            synced = True
            code = DECODED if frames else SKIPPED
        except av.error.FFmpegError as exc:
            print("decode error", type(exc).__name__, exc, file=sys.stderr, flush=True)
            decoder.flush_buffers()
            headers.clear()
            synced = False
            code = RESYNC
            frames = []
            if halves is not None:
                halves.reset()
        if halves is not None and frames:
            since = clock() - last_shift
            want_shift = since >= SHIFT_PERIOD and (since >= 3*SHIFT_PERIOD or not waiting())
            # With JPEGs too, a picture that becomes a JPEG is always measured, so each JPEG
            # carries its own shift and the Mac knows that picture's yaw without a timing guess.
            behind = waiting()
            # A schedule, not a minimum gap: Beni's pictures arrive in bunches (gaps of 0.6 to
            # 23 ms), so a 25 ms minimum gap gave 20.7 a second at 21:28 and 22:11 instead of 30.
            want_jpeg = jpeg and clock() >= jpeg_due - JPEG_EARLY
            if jpeg and behind and not want_jpeg:
                # Behind with JPEGs on: the headset's pictures come first (about 30 a second,
                # 18 at 20:51); each JPEG still carries its own shift.
                want_shift = False
            if want_shift or want_jpeg:
                record = None
                try:
                    luma = frames[-1].reformat(width=WIDTH, height=HEIGHT, format="gray").to_ndarray()
                    record = halves.measure(luma)
                except Exception as exc:          # never let one picture stop the worker
                    print("shift error", type(exc).__name__, exc, file=sys.stderr, flush=True)
                    halves.reset()
                last_shift = clock()
                picture = None
                if want_jpeg:
                    try:
                        picture = encode_jpeg(frames[-1])
                    except Exception as exc:      # never let one picture stop the worker
                        print("jpeg error", type(exc).__name__, exc, file=sys.stderr, flush=True)
                    if picture is not None:
                        last_jpeg = clock()
                        jpeg_due = max(jpeg_due + schedule, last_jpeg - schedule)
                if picture is not None:
                    output.write(REPLY.pack(PICTURE_SHIFT)
                                 + SHIFT_RECORD.pack(*(record or (math.nan,)*4))
                                 + struct.pack(">I", len(picture)) + picture)
                else:
                    output.write(REPLY.pack(REFERENCE) if record is None
                                 else REPLY.pack(SHIFT) + SHIFT_RECORD.pack(*record))
                output.flush()
                continue
        picture = None
        since = clock() - last_jpeg
        # Newest only: skip while the next unit is already waiting, but never for long.
        if jpeg and frames and since >= JPEG_PERIOD and (since >= 2*JPEG_PERIOD or not waiting()):
            try:
                picture = encode_jpeg(frames[-1])
            except Exception as exc:              # never let one picture stop the worker
                print("jpeg error", type(exc).__name__, exc, file=sys.stderr, flush=True)
            if picture is not None:
                last_jpeg = clock()
        if picture is not None:
            output.write(REPLY.pack(PICTURE) + struct.pack(">I", len(picture)) + picture)
        else:
            output.write(REPLY.pack(code))
        output.flush()


# ---- offline measurement -------------------------------------------------------------------

def iter_luma(path, width=WIDTH, height=HEIGHT, keep=None, stats=None):
    """Yield (arrival, luma float32 HxW) decoded from a raw file, one picture at a time."""
    import av
    import numpy as np

    decoder = av.CodecContext.create("hevc", "r")
    decoder.thread_count = 4
    headers = h265.StreamHeaders()
    synced = False
    stats = {} if stats is None else stats
    stats.setdefault("errors", 0)
    for arrived, unit in read_raw(path):
        sample, key = headers.receive(unit)
        if not sample or (not synced and not key):
            continue
        try:
            frames = decoder.decode(av.Packet(sample))
            synced = True
        except av.error.FFmpegError:
            stats["errors"] += 1
            decoder.flush_buffers()
            headers.clear()
            synced = False
            continue
        for frame in frames:
            if keep is None or keep(arrived):
                small = frame.reformat(width=width, height=height, format="gray")
                yield arrived, small.to_ndarray().astype(np.float32)


def decode_raw(path, width=WIDTH, height=HEIGHT, keep=None):
    stats = {}
    return list(iter_luma(path, width, height, keep, stats)), stats["errors"] if stats else 0


def phase_shift(reference, image):
    """(dy, dx, quality): how far image content moved, in pixels (positive = down / right)."""
    import numpy as np

    h, w = reference.shape
    window = np.outer(np.hanning(h), np.hanning(w)).astype(np.float32)
    a = np.fft.fft2((reference - reference.mean()) * window)
    b = np.fft.fft2((image - image.mean()) * window)
    return _correlate(a, b)


class HalfShift:
    """Picture-to-picture motion of the left and right halves, by phase correlation.

    Both halves shifting the same way is a turn (horizontal) or a tilt (vertical). The halves
    moving apart is the picture expanding: Beni moving towards what it sees (negative: away).
    measure() returns (dx, dy, expand, quality) in pixels at 384x288 against the previous
    measured picture, or None for the first picture of a chain.
    """

    def __init__(self, width=WIDTH, height=HEIGHT):
        import numpy as np

        self.half = width // 2
        self.window = np.outer(np.hanning(height), np.hanning(self.half)).astype(np.float32)
        self.previous = None

    def reset(self):
        self.previous = None

    def measure(self, luma):
        import numpy as np

        luma = np.asarray(luma, dtype=np.float32)
        current = []
        for part in (luma[:, :self.half], luma[:, self.half:2*self.half]):
            current.append(np.fft.fft2((part - part.mean()) * self.window))
        previous, self.previous = self.previous, current
        if previous is None:
            return None
        (dyl, dxl, ql), (dyr, dxr, qr) = (_correlate(a, b) for a, b in zip(previous, current))
        return (dxl+dxr)/2, (dyl+dyr)/2, (dxr-dxl)/2, min(ql, qr)


def _correlate(a, b):
    """Peak of the normalised cross power spectrum of two FFTs: (dy, dx, quality)."""
    import numpy as np

    h, w = a.shape
    cross = b * np.conj(a)
    cross /= np.maximum(np.abs(cross), 1e-9)
    corr = np.fft.ifft2(cross).real
    y, x = np.unravel_index(int(np.argmax(corr)), corr.shape)

    def sub(c_minus, c0, c_plus):
        denom = c_minus - 2*c0 + c_plus
        return 0. if abs(denom) < 1e-12 else .5*(c_minus - c_plus)/denom
    dy = y + sub(corr[(y-1) % h, x], corr[y, x], corr[(y+1) % h, x])
    dx = x + sub(corr[y, (x-1) % w], corr[y, x], corr[y, (x+1) % w])
    if dy > h/2:
        dy -= h
    if dx > w/2:
        dx -= w
    return float(dy), float(dx), float(corr[y, x])


def jpeg(luma):
    """Grey JPEG bytes of a luma picture, for a quick look."""
    import av
    import numpy as np

    frame = av.VideoFrame.from_ndarray(np.clip(luma, 0, 255).astype(np.uint8), format="gray")
    encoder = av.CodecContext.create("mjpeg", "w")
    encoder.width, encoder.height = frame.width, frame.height
    encoder.pix_fmt = "yuvj420p"
    encoder.time_base = __import__("fractions").Fraction(1, 60)
    packets = encoder.encode(frame.reformat(format="yuvj420p")) + encoder.encode(None)
    return b"".join(bytes(p) for p in packets)


def best_lag(a, b, early=-.3, late=.6, step=.01):
    """Seconds b trails a at peak correlation, both time-sorted (t, value) lists."""
    import bisect
    import statistics

    if len(a) < 10 or len(b) < 10:
        return None, None

    def at(series, times, t):
        i = bisect.bisect_left(times, t)
        if i <= 0:
            return series[0][1]
        if i >= len(series):
            return series[-1][1]
        (t0, v0), (t1, v1) = series[i-1], series[i]
        return v0 + (v1-v0)*(t-t0)/(t1-t0) if t1 > t0 else v1
    at_, bt = [t for t, _ in a], [t for t, _ in b]
    start, end = max(a[0][0], b[0][0]) + late, min(a[-1][0], b[-1][0]) + early
    grid = [start + i*step for i in range(int((end-start)/step))]
    if len(grid) < 20:
        return None, None
    y = [at(b, bt, t) for t in grid]
    best = None
    for n in range(round(early/step), round(late/step)+1):
        x = [at(a, at_, t - n*step) for t in grid]
        try:
            c = statistics.correlation(x, y)
        except statistics.StatisticsError:
            continue
        if best is None or c > best[0]:
            best = (c, n*step)
    return (round(best[1], 3), round(best[0], 3)) if best else (None, None)


def calibrate(shifts, steady):
    """Pixels per degree of reported pitch from steady (pitch_deg, shift_px) phase medians."""
    import statistics

    if len(steady) < 2 or len({p for p, _ in steady}) < 2:
        return None
    fit = statistics.linear_regression([p for p, _ in steady], [s for _, s in steady])
    px = fit.slope
    return dict(px_per_deg=round(px, 3), intercept_px=round(fit.intercept, 2),
                # Near the centre a pinhole lens has px_per_deg = f * pi/180.
                vertical_fov_deg=round(2*math.degrees(math.atan(HEIGHT/2/(abs(px)*180/math.pi))), 1)
                if px else None,
                points=[[round(p, 2), round(s, 2)] for p, s in steady])


def _main():
    import select as _select

    source = os.fdopen(0, "rb", buffering=0)
    jpeg = "--jpeg" in sys.argv[1:]
    rate = next((int(a[7:]) for a in sys.argv[1:] if a.startswith("--rate=") and a[7:].isdigit()), 0)
    _worker(source, sys.stdout.buffer, jpeg=jpeg, shift="--shift" in sys.argv[1:],
            schedule=1/rate if 10 <= rate <= 60 else None,
            waiting=lambda: bool(_select.select([source], [], [], 0)[0]))


if __name__ == "__main__":
    _main()
