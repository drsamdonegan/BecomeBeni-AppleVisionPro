import pytest

from benibridge.check_timing import Measurement, WIDTH, HEIGHT, transition


def target(left):
    return bytes(200 if (x < WIDTH // 2) == left else 50 for x in range(WIDTH)) * HEIGHT


def test_detects_both_panels_and_rejects_global_exposure():
    assert transition(target(True), target(False), False)
    assert not transition(target(True), target(False), True)
    assert not transition(bytes(WIDTH*HEIGHT), target(True), True)
    assert not transition(target(True), target(True), False)


def test_timing_requires_stable_order_and_repeated_confirmation():
    m = Measurement()
    for i in range(6):
        stamp = 10_000_000 + 2_000_000*i
        left = bool(i % 2)
        for delay in (-100_000, -60_000, -20_000):
            m.observe(target(not left), stamp+delay, stamp+delay+15_000)
        m.change(stamp, left)
        m.observe(target(left), stamp-100, stamp+1000)
        assert m.candidate is None
        m.observe(target(left), stamp+100_000, stamp+120_000)
        assert len(m.samples) == i
        m.observe(target(left), stamp+140_000, stamp+160_000)
    assert m.samples == [(100, 120)]*6
    assert "median=20.0 ms" in " ".join(m.report())


@pytest.mark.parametrize("lag", [0, 1_300_000])
def test_missing_changes_or_late_samples_never_claim_a_result(lag):
    m = Measurement()
    for dt in (0, 10_000, 20_000):
        m.observe(target(True), dt, dt+100)
    m.change(25_000, False)
    for dt in (0, 10_000):
        m.observe(target(False), 25000+lag+dt, 30000+lag+dt)
    assert not m.samples and "median" not in " ".join(m.report())


def test_six_changes_through_real_hevc_with_a_simulated_camera_and_clock(monkeypatch):
    import asyncio
    from dataclasses import replace
    from types import SimpleNamespace
    from benibridge import check_timing
    from benibridge.robot_link.resilient import PictureEncoder
    av = pytest.importorskip("av")

    encoder = PictureEncoder()
    pictures = {}
    for left in (True, False):
        frame = av.VideoFrame(160, 120, "yuv420p")
        plane = frame.planes[0]
        row = bytes(200 if (x < 80) == left else 50 for x in range(plane.line_size))
        plane.update(row * plane.height)
        for plane in frame.planes[1:]:
            plane.update(bytes([128]) * plane.buffer_size)
        pictures[left] = encoder.encode(frame, 0)

    class Scene:
        now = 1_000_000
        left = next_left = True
        changed = 0
        closed = False
        returncode = None

        async def start(self, *args, **kwargs):
            self.stdin = self.stdout = self
            return self

        def write(self, command):
            assert command in (b"L\n", b"R\n")
            self.next_left = command == b"L\n"
            self.changed = self.now

        async def drain(self):
            pass

        async def readline(self):
            return str(self.now).encode() + b"\n"

        def close(self):
            self.closed = True

        async def wait(self):
            assert self.closed

    scene = Scene()

    class Camera:
        connected = False

        async def connect(self):
            self.connected = True

        async def video_frames(self):
            for _ in range(320):
                assert self.connected
                scene.now += 50_000
                if scene.now - scene.changed >= 150_000:
                    scene.left = scene.next_left
                yield replace(pictures[scene.left], bridge_rx_us=scene.now - 20_000)

        async def close(self):
            self.connected = False

    camera = Camera()
    monkeypatch.setattr(check_timing, "time", SimpleNamespace(
        monotonic=lambda: scene.now / 1e6, time_ns=lambda: scene.now * 1000))
    monkeypatch.setattr(asyncio, "create_subprocess_exec", scene.start)
    measurement = Measurement()
    asyncio.run(check_timing.exercise(camera, measurement))
    assert measurement.samples == [(130.0, 150.0)] * 6
    assert scene.closed and not camera.connected
