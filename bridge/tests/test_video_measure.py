"""Raw recording, the never-stopping live decoder and the picture shift maths."""
import io
import math

import pytest

np = pytest.importorskip("numpy")

from benibridge import h265, video_measure as vm

VPS, SPS, PPS = (bytes([t << 1, 1, 0xAA]) for t in (32, 33, 34))
IDR = bytes([19 << 1, 1, 0xBB])
TRAIL = bytes([1 << 1, 1, 0xCC])


def unit(*nals):
    return b"".join(b"\x00\x00\x00\x01" + n for n in nals)


def test_key_unit_detects_random_access_pictures():
    assert vm.key_unit(unit(VPS, SPS, PPS, IDR)) and not vm.key_unit(unit(TRAIL))
    assert h265.is_irap(19)


def test_raw_file_round_trips(tmp_path):
    path = tmp_path / "x.hevcraw"
    rec = vm.RawRecorder(path)
    rec.write(1.25, b"abc")
    rec.write(1.5, b"defg")
    rec.close()
    assert list(vm.read_raw(path)) == [(1.25, b"abc"), (1.5, b"defg")]
    assert rec.units == 2 and rec.bytes == path.stat().st_size == 2*vm.RAW_HEADER.size + 7
    with pytest.raises(FileExistsError):
        vm.RawRecorder(path)


def test_units_never_leave_a_partial_picture():
    units = vm.Units(more=2)
    assert units.add(b"ab", 2, 1.0) is None
    assert units.add(b"cd", 0, 1.1) == (1.0, b"abcd")
    big = b"x"*(vm.MAX_UNIT//2+1)
    assert units.add(big, 2, 2.0) is None and units.add(big, 2, 2.1) is None   # oversize: dropped
    assert units.add(b"ok", 0, 2.2) == (2.2, b"ok")


class FakeProc:
    """A worker answering one byte per unit; can fall behind or exit."""

    def __init__(self, decoder):
        self.decoder = decoder
        self.stdin = self
        self.returncode = None
        r, w = __import__("os").pipe()
        self.r, self.w = r, w
        self.stdout = io.FileIO(r, "rb")
        self.received = []

    def write(self, data):
        self.received.append(data)

    def flush(self):
        pass

    def answer(self, codes):
        __import__("os").write(self.w, bytes(codes))

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode


def make(clock):
    procs = []

    def spawn():
        procs.append(FakeProc(None))
        return procs[-1]
    return vm.LiveDecoder(spawn=spawn, clock=clock), procs


def settle(decoder, proc, n):
    import time
    for _ in range(200):
        if len(proc.received) >= n:
            return
        time.sleep(.001)


def test_live_decoder_starts_at_a_key_counts_and_drops_to_the_next_key_when_behind():
    now = [0.]
    decoder, procs = make(lambda: now[0])
    key, other = unit(VPS, SPS, PPS, IDR), unit(TRAIL)
    decoder.feed(0., other)                        # before any key: dropped
    assert decoder.counts["dropped"] == 1 and decoder.counts["sent"] == 0
    decoder.feed(.01, key)
    for i in range(vm.MAX_PENDING-1):
        decoder.feed(.02+i*.01, other)
    assert decoder.counts["sent"] == vm.MAX_PENDING
    decoder.feed(1., other)                        # behind: drop until a key
    decoder.feed(1.1, other)
    assert decoder.counts["drop_events"] == 1 and decoder.counts["dropped"] == 3
    settle(decoder, procs[0], vm.MAX_PENDING)
    procs[0].answer([vm.DECODED]*20 + [vm.RESYNC] + [vm.SKIPPED]*9)
    decoder.poll()
    assert decoder.counts["decoded"] == 20 and decoder.counts["resyncs"] == 1
    assert decoder.counts["skipped"] == 9 and not decoder.pending
    decoder.feed(1.2, other)                       # still waiting for a key
    decoder.feed(1.3, key)
    assert decoder.counts["sent"] == vm.MAX_PENDING + 1
    assert [e[1] for e in decoder.events] == ["decoder behind, dropping to the next key picture",
                                              "decode error, waiting for a key picture"]
    decoder.close()


def test_live_decoder_restarts_an_exited_worker_at_most_once_a_second():
    now = [0.]
    decoder, procs = make(lambda: now[0])
    procs[0].returncode = 1
    now[0] = .5
    decoder.feed(.5, unit(VPS, SPS, PPS, IDR))     # too soon: dropped, no restart
    assert len(procs) == 1 and decoder.counts["dropped"] == 1
    now[0] = 1.2
    decoder.feed(1.2, unit(VPS, SPS, PPS, IDR))
    assert len(procs) == 2 and decoder.counts["restarts"] == 1 and decoder.counts["sent"] == 1
    decoder.close()


def textured(shift_y=0, shift_x=0, size=(288, 384)):
    rng = np.random.default_rng(7)
    h, w = size
    big = rng.random((h+80, w+80)).astype(np.float32)
    k = np.ones(5, np.float32)/5                               # smooth a little
    big = np.apply_along_axis(lambda r: np.convolve(r, k, "same"), 1, big)
    big = np.apply_along_axis(lambda c: np.convolve(c, k, "same"), 0, big)*255
    return big[40-shift_y:40-shift_y+h, 40-shift_x:40-shift_x+w]


@pytest.mark.parametrize("dy,dx", [(0, 0), (12, 0), (-17, 3), (5, -9)])
def test_phase_shift_finds_whole_pixel_shifts(dy, dx):
    got_y, got_x, quality = vm.phase_shift(textured(), textured(dy, dx))
    assert got_y == pytest.approx(dy, abs=.3) and got_x == pytest.approx(dx, abs=.3) and quality > .2


def test_calibration_from_steady_points():
    steady = [(-5.2, -43.), (0., 1.), (5.4, 45.)]
    fit = vm.calibrate([], steady)
    assert fit["px_per_deg"] == pytest.approx(8.3, abs=.1)
    f = fit["px_per_deg"]*180/math.pi
    assert fit["vertical_fov_deg"] == pytest.approx(2*math.degrees(math.atan(144/f)), abs=.1)
    assert vm.calibrate([], [(1., 2.)]) is None


def test_best_lag_finds_a_delay():
    a = [(i*.02, math.sin(i*.02*3)) for i in range(400)]
    b = [(t+.12, v*2) for t, v in a]
    lag, corr = vm.best_lag(a, b)
    assert lag == pytest.approx(.12, abs=.011) and corr > .99


def test_jpeg_encodes_a_grey_picture():
    data = vm.jpeg(textured())
    assert data[:2] == b"\xff\xd8" and len(data) > 1000


def hevc_units(shifts, size=(720, 960)):
    """Encode textured pictures moved by the given vertical shifts (full-size pixels)."""
    import av
    from fractions import Fraction

    enc = av.CodecContext.create("libx265", "w")
    enc.width, enc.height, enc.pix_fmt = size[1], size[0], "yuv420p"
    enc.time_base = Fraction(1, 60)
    enc.options = {"x265-params": "log-level=none:keyint=30:bframes=0", "preset": "ultrafast"}
    rng = np.random.default_rng(1)
    base = rng.random((size[0]//8+60, size[1]//8+4)).astype(np.float32)
    big = np.kron(base, np.ones((8, 8), np.float32))*220
    out = []
    for i, dy in enumerate(shifts):
        y0 = 200 - dy
        luma = big[y0:y0+size[0], 16:16+size[1]].astype(np.uint8)
        frame = av.VideoFrame.from_ndarray(np.stack([luma]*3, -1), format="rgb24").reformat(format="yuv420p")
        frame.pts = i
        out += [bytes(p) for p in enc.encode(frame)]
    out += [bytes(p) for p in enc.encode(None)]
    return out


def test_worker_and_offline_decode_measure_a_real_hevc_stream(tmp_path):
    pytest.importorskip("av")
    shifts = [0]*20 + [40]*20 + [-40]*20
    units = hevc_units(shifts)
    path = tmp_path / "s.hevcraw"
    rec = vm.RawRecorder(path)
    for i, u in enumerate(units):
        rec.write(i/60, u)
    rec.close()
    stats = {}
    pics = list(vm.iter_luma(path, stats=stats))
    assert len(pics) == len(shifts) and stats["errors"] == 0
    ref = pics[10][1]
    up = vm.phase_shift(ref, pics[30][1])[0]
    down = vm.phase_shift(ref, pics[50][1])[0]
    assert up == pytest.approx(40*288/720, abs=.6) and down == pytest.approx(-40*288/720, abs=.6)
    # The worker answers one byte per unit and never exits on a broken unit.
    src = io.BytesIO(b"".join(__import__("struct").pack(">I", len(u)) + u
                              for u in units[:5] + [b"\x00\x00\x00\x01\x02\x01garbage"] + units[5:]))
    dst = io.BytesIO()
    vm._worker(src, dst)
    codes = dst.getvalue()
    assert len(codes) == len(units) + 1 and codes.count(vm.DECODED) >= len(units) - 30
