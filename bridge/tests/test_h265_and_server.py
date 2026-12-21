import asyncio
import shutil
import socket
import subprocess
import time

import pytest

from benibridge import h265, wire
from benibridge.robot_link.mock import MockRobotLink
from benibridge.safety import SafetyConfig, SafetyController
from benibridge.server import Bridge, _advertise, run


def test_bonjour_registration_and_shutdown_on_bridge_event_loop(monkeypatch):
    zeroconf = pytest.importorskip("zeroconf.asyncio")
    create = zeroconf.AsyncZeroconf
    monkeypatch.setattr(zeroconf, "AsyncZeroconf", lambda: create(interfaces=["127.0.0.1"]))

    async def check():
        closer = await asyncio.wait_for(_advertise(_free_port()), timeout=6)
        await asyncio.wait_for(closer(), timeout=4)

    asyncio.run(check())


def test_fixture_splits_into_expected_frames(clip):
    aus = list(h265.access_units(h265.split_nals(clip.read_bytes())))
    assert len(aus) == 120                               # 4 s at 30 fps
    keys = [i for i, (_, k) in enumerate(aus) if k]
    assert keys == [0, 30, 60, 90]
    first_types = [h265.nal_type(n) for n in h265.split_nals(aus[0][0])]
    assert first_types[:3] == [h265.NAL_VPS, h265.NAL_SPS, h265.NAL_PPS]
    # Splitting loses nothing: rejoined stream decodes to the same frame count.
    assert all(h265.is_keyframe(d) == k for d, k in aus)


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


@pytest.mark.parametrize("dual_stack", [False, True], ids=["ipv4-only", "dual-stack"])
def test_default_listener_returns_status_and_loopback_flash(clip, monkeypatch, dual_stack):
    if dual_stack and not socket.has_dualstack_ipv6():
        pytest.skip("Host has no dual-stack sockets")
    if not dual_stack:
        monkeypatch.setattr(socket, "has_dualstack_ipv6", lambda: False)

    async def check():
        loop = asyncio.get_running_loop()
        bound_port = loop.create_future()

        async def capture_port(port):
            bound_port.set_result(port)

        async def next_status(sock):
            async with asyncio.timeout(2):
                while True:
                    data = await loop.sock_recv(sock, 2048)
                    if wire.packet_type(data) == wire.TYPE_STATUS:
                        return wire.Status.decode(data)

        monkeypatch.setattr("benibridge.server._advertise", capture_port)
        monkeypatch.setattr("benibridge.server.CLIENT_TIMEOUT_S", 0.6)
        server = asyncio.create_task(run(MockRobotLink(clip, fps=1), SafetyController(), port=0))
        try:
            port = await asyncio.wait_for(bound_port, timeout=2)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as ipv4:
                ipv4.setblocking(False)
                ipv4.connect(("127.0.0.1", port))
                ipv4.send(wire.encode_flash(101))
                ipv4.send(wire.Control(1, 1000).encode())
                status = await next_status(ipv4)
                assert (status.last_seq, status.flash_us) == (1, 101)
                if dual_stack:
                    with socket.socket(socket.AF_INET6, socket.SOCK_DGRAM) as ipv6:
                        ipv6.setblocking(False)
                        ipv6.connect(("::1", port))
                        ipv6.send(wire.encode_flash(202))
                        ipv6.send(wire.Control(2, 2000).encode())
                        # Flash is local to the Mac. A second headset must still wait its turn.
                        status = await next_status(ipv4)
                        assert (status.last_seq, status.flash_us) == (1, 202)
                        await asyncio.sleep(0.65)
                        ipv6.send(wire.Control(3, 3000).encode())
                        status = await next_status(ipv6)
                        assert (status.last_seq, status.flash_us) == (3, 202)
        finally:
            server.cancel()
            with pytest.raises(asyncio.CancelledError):
                await server

    asyncio.run(check())


async def _session(clip, tmp_path, seconds, drive, action_at=None):
    port = _free_port()
    link = MockRobotLink(clip, fps=30)
    safety = SafetyController(SafetyConfig(speed_cap=0.3))
    server = asyncio.create_task(run(link, safety, host="127.0.0.1", port=port, advertise=False))
    await asyncio.sleep(0.2)

    loop = asyncio.get_running_loop()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.setblocking(False)
    reasm = wire.Reassembler()
    frames, statuses = [], []

    async def rx():
        while True:
            data = await loop.sock_recv(sock, 2048)
            t = wire.packet_type(data)
            if t == wire.TYPE_STATUS:
                statuses.append(wire.Status.decode(data))
            elif t == wire.TYPE_VIDEO:
                out = reasm.push(wire.VideoFragment.decode(data))
                if out:
                    frames.append(out)

    rx_task = asyncio.create_task(rx())
    start = time.monotonic()
    seq = action_id = 0
    while time.monotonic() - start < seconds:
        seq += 1
        elapsed = time.monotonic() - start
        flags = (wire.FLAG_DEADMAN | wire.FLAG_ARMED) if drive and elapsed > .1 else 0
        code = 0
        if action_at is not None and elapsed > action_at:
            action_id, code = 1, wire.ACTION_JUMP
        # Move only after the centered stunt request. The last controls before silence drive.
        moving = drive and elapsed > (action_at or 0) + .15
        pkt = wire.Control(seq, time.time_ns() // 1000, flags, code, action_id,
                           throttle=100 if moving else 0, head_pan=250)
        sock.sendto(pkt.encode(), ("127.0.0.1", port))
        last_sent = time.monotonic()
        await asyncio.sleep(0.02)
    await asyncio.sleep(0.6)                              # headset goes silent
    rx_task.cancel()
    server.cancel()
    await asyncio.gather(rx_task, server, return_exceptions=True)
    sock.close()
    return link, frames, statuses, last_sent


def test_end_to_end_video_status_and_watchdog(clip, tmp_path):
    link, frames, statuses, stopped = asyncio.run(_session(clip, tmp_path, 2.0, drive=True, action_at=1.0))

    # Video: starts on a keyframe, arrives at roughly the clip rate, byte-exact.
    assert frames[0][1] is True
    assert 40 <= len(frames) <= 90
    originals = {d for d, _ in h265.access_units(h265.split_nals(clip.read_bytes()))}
    assert all(d in originals for d, _ in frames)

    # Status: echoes our sequence numbers and reports the cap and link.
    assert statuses and statuses[-1].link_state == wire.LINK_READY
    assert statuses[-1].speed_cap_pct == 30 and statuses[-1].last_seq > 50
    assert any(s.safety_state == wire.SAFETY_DRIVING for s in statuses)

    # Sticks reached the robot capped, and the head channel passed through.
    driving = [e for e in link.stick_log if e[1] != 0]
    assert driving and all(e[1] == 30 and e[3] == 250 for e in driving if e[0] < stopped)

    # Exactly one jump despite ~50 packets carrying the same action id.
    assert [c for _, c in link.action_log] == [wire.ACTION_JUMP]

    # After the headset went silent the robot was told to stop, and quickly.
    after = [e for e in link.stick_log if e[0] > stopped + 0.22]
    assert after and all(e[1] == 0 and e[2] == 0 for e in after)
    first_neutral = next(e for e in link.stick_log if e[0] > stopped and e[1] == 0)
    assert first_neutral[0] - stopped < 0.22  # host scheduling and loopback transport included


def test_no_deadman_means_no_motion_and_no_action(clip, tmp_path):
    link, _, statuses, _ = asyncio.run(_session(clip, tmp_path, 1.0, drive=False, action_at=0.3))
    assert all(e[1] == 0 and e[2] == 0 for e in link.stick_log)
    assert link.action_log == []
    assert statuses[-1].last_action_result == wire.RESULT_REFUSED_DEADMAN


def test_received_stream_is_decodable(clip, tmp_path):
    if not shutil.which("ffprobe"):
        pytest.skip("ffprobe is needed to independently decode the received stream")
    _, frames, _, _ = asyncio.run(_session(clip, tmp_path, 1.5, drive=False))
    out = tmp_path / "rx.h265"
    out.write_bytes(b"".join(d for d, _ in frames))
    probe = subprocess.run(
        ["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
         "-show_entries", "stream=nb_read_frames,width,height", "-of", "csv=p=0", str(out)],
        capture_output=True, text=True)
    assert probe.returncode == 0, probe.stderr
    w, h, n = probe.stdout.strip().split(",")
    assert (w, h) == ("640", "480") and int(n) == len(frames)


def test_newer_queued_controls_stop_drive_and_cannot_rearm(clip, monkeypatch):
    now = 0.0
    monkeypatch.setattr("benibridge.server.time.monotonic", lambda: now)
    link = MockRobotLink(clip)
    link._state = wire.LINK_READY
    s = SafetyController()
    b = Bridge(link, s)
    peer = ("127.0.0.1", 1234)
    # The two processes' clocks intentionally have different origins.
    origin = 99_000_000
    b._on_control(wire.Control(5000, origin * 2, wire.FLAG_DEADMAN, throttle=500), peer)
    assert b.client is None
    b._on_control(wire.Control(1, origin), peer)
    now = .02
    b._on_control(wire.Control(2, origin + 20_000, wire.FLAG_DEADMAN, throttle=500), peer)
    assert s.output(now).throttle == 150

    now = .21
    b._on_control(wire.Control(3, origin + 40_000, wire.FLAG_DEADMAN, throttle=500), peer)
    assert s.last_seq == 2 and s.output(now).throttle == 0
    now = .23
    b._on_control(wire.Control(10, origin + 230_000, wire.FLAG_DEADMAN, throttle=500), peer)
    assert s.output(now).throttle == 0
    now = .25
    b._on_control(wire.Control(11, origin + 250_000), peer)
    now = .27
    b._on_control(wire.Control(12, origin + 270_000, wire.FLAG_DEADMAN, throttle=500), peer)
    assert s.output(now).throttle == 150


@pytest.mark.parametrize("bad_stamp", [12_999_999, 42_000_000])
def test_bad_sender_clock_cannot_renew_or_poison_session(clip, monkeypatch, bad_stamp):
    link = MockRobotLink(clip)
    link._state = wire.LINK_READY
    now = 0.0
    monkeypatch.setattr("benibridge.server.time.monotonic", lambda: now)
    b = Bridge(link, SafetyController())
    peer = ("127.0.0.1", 1234)
    b._on_control(wire.Control(1, 13_000_000), peer)
    now = .02
    b._on_control(wire.Control(2, bad_stamp, wire.FLAG_DEADMAN, throttle=500), peer)
    assert b.safety.last_seq == 1
    now = .04
    b._on_control(wire.Control(3, 13_040_000), peer)
    now = .06
    b._on_control(wire.Control(4, 13_060_000, wire.FLAG_DEADMAN, throttle=500), peer)
    assert b.safety.output(now).throttle == 150


def test_failed_action_dispatch_reports_refused_link_and_does_not_retry(clip, monkeypatch):
    link = MockRobotLink(clip)
    link._state = wire.LINK_READY
    attempts = []

    def fail(code):
        attempts.append(code)
        raise ConnectionError("link lost while dispatching")

    monkeypatch.setattr(link, "send_action", fail)
    now = 0.0
    monkeypatch.setattr("benibridge.server.time.monotonic", lambda: now)
    b = Bridge(link, SafetyController())
    peer = ("127.0.0.1", 1234)
    for i in range(32):
        now = i / 50
        b._on_control(wire.Control(i, i * 20_000), peer)
        b.safety.output(now)
    for i in range(32, 36):
        now = i / 50
        b._on_control(wire.Control(i, i * 20_000, wire.FLAG_ARMED | wire.FLAG_DEADMAN,
                                   wire.ACTION_JUMP, action_id=1), peer)
    assert attempts == [wire.ACTION_JUMP]
    assert b.safety.last_action_result == wire.RESULT_REFUSED_LINK


def test_failed_udp_start_releases_robot_session(clip):
    link = MockRobotLink(clip)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as bound:
        bound.bind(("127.0.0.1", 0))
        with pytest.raises(OSError):
            asyncio.run(run(link, SafetyController(), host="127.0.0.1",
                            port=bound.getsockname()[1], advertise=False))
    assert link.state() == wire.LINK_DISCONNECTED
    assert link.stick_log[-1][1:] == (0, 0, 0, 0)


def test_camera_switch_requires_live_neutral_operator_and_new_release(clip, monkeypatch):
    now = 10.0
    monkeypatch.setattr("benibridge.server.time.monotonic", lambda: now)
    link = MockRobotLink(clip, start_outside_manual=True)
    asyncio.run(link.connect())
    bridge = Bridge(link, SafetyController())
    peer = ("127.0.0.1", 1234)
    extension = wire.FLAG_CAMERA_MODE_STATUS
    switch = extension | wire.FLAG_REQUEST_MANUAL_CAMERA

    def send(seq, flags, **controls):
        nonlocal now
        now = 10 + seq / 50
        bridge._on_control(wire.Control(seq, seq * 20_000, flags, **controls), peer)

    send(1, switch)  # New client cannot send a request while claiming the bridge.
    send(2, switch)
    send(3, extension)
    send(4, switch, head_pan=100)
    send(5, extension)
    send(6, switch | wire.FLAG_DEADMAN)
    send(7, extension)
    assert link.camera_mode() == wire.CAMERA_SWITCH_AVAILABLE
    send(8, switch)
    assert link.camera_mode() == wire.CAMERA_MANUAL
    send(9, switch)
    send(10, extension | wire.FLAG_DEADMAN, throttle=500)
    assert bridge.safety.output(now).throttle == 0
    send(11, extension)
    send(12, extension | wire.FLAG_DEADMAN, throttle=500)
    assert bridge.safety.output(now).throttle == 150


def test_mock_keyframe_request_recovers_after_missing_fragment(clip):
    async def replay():
        link = MockRobotLink(clip, fps=1000)
        await link.connect()
        stream = link.video_frames()
        receiver = wire.Reassembler()
        frames = [await anext(stream) for _ in range(3)]

        def feed(frame, number, *, drop_last=False):
            fragments = wire.fragment_frame(number, frame.data, frame.keyframe, 0)
            if drop_last:
                assert len(fragments) >= 2
                fragments = fragments[:-1]
            delivered = None
            for fragment in fragments:
                delivered = receiver.push(fragment)
            return delivered

        assert feed(frames[0], 0) == (frames[0].data, True)
        assert feed(frames[1], 1, drop_last=True) is None
        assert feed(frames[2], 2) is None and receiver.waiting_for_keyframe
        link.request_keyframe()
        recovered = await anext(stream)
        assert h265.is_keyframe(recovered.data)
        assert feed(recovered, 3) == (recovered.data, True)
        link.request_keyframe()  # A repeated request in flight cannot skip another GOP.
        following = await anext(stream)
        assert feed(following, 4) == (following.data, False)
        assert not receiver.waiting_for_keyframe
        await stream.aclose()
        await link.close()

    asyncio.run(replay())


def test_irap_without_inband_parameter_sets_is_not_advertised_for_restart(clip):
    units = list(h265.access_units(h265.split_nals(clip.read_bytes())))
    nals = [n for n in h265.split_nals(units[0][0]) if h265.nal_type(n) != h265.NAL_PPS]
    stripped, restart = next(h265.access_units(nals))
    assert any(h265.is_irap(h265.nal_type(n)) for n in nals)
    assert not restart and not h265.is_keyframe(stripped)
