"""Only in-memory datagrams. No robot identity, camera request or device sockets."""
import hmac
import os
from types import SimpleNamespace

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import paired_runtime
from benibridge.feedback import BATCH, MODE, POWER, ROBOT
from benibridge.folded_pan import FoldedLink
from benibridge.pan_bounded import BoundedGuard, BoundedPeer, BoundedTrial
from benibridge.pan_reverse import LiveTurns, ReverseTrial
from benibridge.pan_tracking import TrackingGuard, TrackingTrial
from benibridge.pan_smooth import LeftTrial, SmoothGuard, SmoothTrial
from benibridge.pan_monitor import Monitor
from benibridge.pan_trial import Guard, Headset, Stop, Trial, words

KEY = b"012345678912"
SID = "12345678-1234-4567-abcd-1234567890ab"
PEER = ("192.168.7.2", 12345)
BODY = dict(robot_state=0, velocity=0, pitch_angle=-11, roll_angle=-4,
            gimbal_angle=-337, abnormal_flags=0)
MANUAL = dict(current_mode=1, sub_mode=0, is_locked=1, is_paused=0, ego_active=0,
              sub_mode_state=bytes(14))
POWER_INFO = dict(soc=72, power_bits=0, abnormal_flags=0)


def packet(text):
    data = f"pan1 {SID} {text}".encode()
    return data + hmac.digest(KEY, data, "sha256")


def test_link_swift_vector_fresh_challenge_and_peer(monkeypatch):
    link = Headset(KEY)
    monkeypatch.setattr("secrets.token_hex", lambda _: "0123456789abcdef01020304")
    hello = packet("hello")
    link.read(hello[:-1], PEER, 0)
    assert link.peer is None
    link.read(hello, PEER, 0)
    assert link.peer == PEER
    for _ in range(7):
        link.ask("turn", 1)
    reply = packet("pose 7 0123456789abcdef01020304 -80")
    assert reply[-32:].hex() == "47c9cc2e5db175243d43fad2249c5e135c02f031f44c488a2e46fb92e471bc64"
    assert link.read(reply, ("192.168.7.3", 12345), 1.01) is None
    assert link.read(reply.replace(b"-80", b"-70"), PEER, 1.01) is None
    assert link.read(reply, PEER, 1.01) == (1, -80)
    assert link.read(reply, PEER, 1.03) is None
    assert link.read(packet("pose 6 0123456789abcdef01020304 80"), PEER, 1.03) is None
    link.ask("turn", 1.04)
    assert link.read(packet("pose 8 0123456789abcdef01020304 80"), PEER, 1.16) is None
    with pytest.raises(Stop):
        link.read(packet("stop"), PEER, 1.17)


def encode(g, topic, fields):
    msg = g.feedback.types[topic]()
    for key, val in fields.items():
        setattr(msg.data, key, val)
    return msg.SerializeToString()


def status(g, stamp):
    for topic, fields in ((ROBOT, BODY), (MODE, MANUAL), (POWER, POWER_INFO)):
        g.observe(topic, encode(g, topic, fields), stamp)


@pytest.fixture
def runtime():
    if not paired_runtime.ROOT.exists():
        pytest.skip("optional pinned transport missing")
    return paired_runtime.load()


def test_locked_packets_differ_only_in_pan(runtime):
    _, media = runtime
    frames = words(media)
    assert set(frames) == {0, -1, 1}
    for side in (0, 1, -1):
        hb = media.RcHeartbeat.unpack(frames[side])
        assert hb.ch0 == hb.ch1 == 1000
        assert hb.ch2 == 1000 + 180*side
        assert hb.ch3 == hb.roll == 31
        assert hb.islock == hb.min_turn_mode == hb.nav_flag == 1
        assert not any((hb.ispause, hb.jump_cmd, hb.flip_cmd, hb.jump_mode, hb.third_person_mode))
        hb.ch2 = 1000
        assert hb.pack() == frames[0]


def test_wrong_format_blocks_start(runtime, monkeypatch):
    _, media = runtime
    monkeypatch.setattr(media, "heartbeat_from_controls", lambda *a, **k: media.RcHeartbeat())
    with pytest.raises(Stop, match="format"):
        words(media)


def test_rate_mismatch_and_held_packet_stop_between_writes(runtime):
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    guard = SmoothGuard()
    link = FoldedLink(lambda _: None, (private, os.urandom(16), dev.public_key().public_bytes_raw()),
                      guard, *runtime, smooth=True)
    with pytest.raises(Stop, match="mismatch"):
        link.update(TrackingTrial(), 0)
    guard.started = True
    link.core.ucp.rx_hold[42] = (1, b"", 0)
    with pytest.raises(Stop, match="gap"):
        link.update(SmoothTrial(), 0)
    assert not link.issued
    link.close()


@pytest.mark.parametrize("topic,fields", [
    (MODE, dict(MANUAL, is_locked=0)), (MODE, dict(MANUAL, is_paused=1)),
    (MODE, dict(MANUAL, ego_active=1)), (MODE, dict(MANUAL, sub_mode=2)),
    (MODE, dict(MANUAL, sub_mode_state=b"\x01" + bytes(13))),
    (MODE, dict(MANUAL, sub_mode_state=bytes(5))), (MODE, {}),
    (ROBOT, dict(BODY, velocity=1)), (ROBOT, dict(BODY, robot_state=3)),
    (ROBOT, dict(BODY, pitch_angle=25)), (ROBOT, dict(BODY, abnormal_flags=2)),
    (POWER, dict(POWER_INFO, soc=10)), (POWER, dict(POWER_INFO, abnormal_flags=1)),
    (BATCH, {}),
])
def test_every_status_checked_and_failure_latches(topic, fields):
    g = Guard()
    status(g, 0)
    g.started = True
    g.observe(topic, encode(g, topic, fields), .05)
    status(g, .1)
    with pytest.raises(Stop):
        g.ready(.1)


def test_zero_velocity_needs_full_second_and_expiry_stops():
    g = Guard()
    for i in range(10):
        status(g, i/10)
    g.sample(ROBOT, dict(BODY, velocity=-1), .99)
    for i in range(10, 20):
        status(g, i/10)
        assert not g.ready(i/10)
    status(g, 2)
    assert g.ready(2)
    g.started = True
    with pytest.raises(Stop, match="expired"):
        g.ready(2.27)


def turn(t, sign=1):
    if 2.5 <= t < 4:
        return sign*min(80, round(400*(t-2.5)))
    if 4 <= t < 4.2:
        return sign*round(400*(4.2-t))
    if t >= 5:
        return -sign*min(80, round(400*(t-5)))
    return 0


@pytest.mark.parametrize("sign", [1, -1])
@pytest.mark.parametrize("tracking", [False, True, "smooth", "live", "sweep", "left", "reverse", "turns",
                                      "bounded", "bounded_gap", "bounded_recovery"])
def test_fake_robot_real_transport(monkeypatch, runtime, sign, tracking):
    gap = tracking == "bounded_gap"
    recovery = tracking == "bounded_recovery"
    if gap or recovery:
        # At 2.7 s the countdown is still passive. At 4.5 s Beni is
        # returning from the first turn and still receiving active frames.
        gap_start = 540 if gap else 900
        tracking = "bounded"
    now = 0.
    monkeypatch.setattr("time.monotonic", lambda: now)
    transport, media = runtime
    to_app, to_device, frames, topics = [], [], [], []
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    guard, trial = (TrackingGuard(), TrackingTrial()) if tracking else (Guard(), Trial())
    smooth = tracking in ("smooth", "live", "sweep", "left", "reverse", "turns", "bounded")
    live = tracking in ("live", "turns", "bounded")
    monitor = Monitor() if live else None
    if gap or recovery:
        headset = BoundedPeer(KEY, monitor)
        headset.read(packet("hello"), PEER, 0.)
        pending = None
    answers = []
    frames_in = []
    video = SimpleNamespace(receive=lambda *a, **kw: frames_in.append(kw)) if live else None
    if smooth:
        guard = BoundedGuard(monitor) if tracking == "bounded" else SmoothGuard(monitor)
        trial = (BoundedTrial() if tracking == "bounded" else LiveTurns() if tracking == "turns" else
                 ReverseTrial() if tracking == "reverse" else LeftTrial() if tracking == "left"
                 else SmoothTrial(live=live, sweep=tracking == "sweep"))
    link = FoldedLink(to_device.append, (private, pair_id, dev.public_key().public_bytes_raw()),
                      guard, transport, media, smooth=smooth, video=video)
    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)
    observe = device._sample

    def sample(topic, payload):
        topics.append(topic)
        if live and topic != transport.TOPIC_SEC_APP:
            from nebi.catalog.registry import CATALOG
            from nebi.transport.zenoh_proto import normalize_proto_for_videotrans
            kind, body = transport.env_parse(payload)
            assert kind == "sealed"
            plain = device.chan.open(body, topic=transport.aad_suffix(topic))
            msg = CATALOG.get_proto_class(topic.removeprefix("app")).FromString(plain)
            expected = type(msg)()
            expected.data.version = 1
            normalize_proto_for_videotrans(expected.data)
            answers.append(msg.data == expected.data)
            return
        observe(topic, payload)

    device._sample = sample
    device.ucp.on_hb = lambda raw: frames.append((now, raw)) if len(raw) == 8 else None

    def exchange():
        for _ in range(35):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                link.receive(to_app.pop(0), now)
        pytest.fail("session did not settle")

    exchange()
    assert link.ready and not frames
    if tracking in ("turns", "bounded"):
        link.warm_camera(now)
        exchange()
    if live:
        link.core.ucp.on_media(1, b"test", 5)
        assert frames_in == [{"arrived": now}]
        if tracking in ("turns", "bounded"):
            link.warm_camera(now)
            exchange()
            # Stand in for CameraFirst observing the decoder sync.
            link.preview.key_pictures = 1
            assert not frames and not link.issued
    delta = {raw: side*(1 if smooth else 6) for side, raw in link.frames.items()}
    for i in range(3600 if tracking else 1500):
        now = i*.005
        if i % 20 == 0 and not ((gap or recovery) and i == gap_start + 20):
            if live:
                monitor.send(SimpleNamespace(sendto=lambda *_: None), SimpleNamespace(
                    key=KEY, sid=SID, peer=PEER), now, b"test", now)
                monitor.receipt(monitor.number, now)
            body_status = BODY
            if tracking:
                moved = sum(delta[raw] for t, raw in frames if now-t >= .095)
                body_status = dict(BODY, gimbal_angle=BODY["gimbal_angle"] - moved)
            for topic, fields in ((ROBOT, body_status), (MODE, MANUAL), (POWER, POWER_INFO)):
                body = encode(guard, topic, fields)
                device._put(topic, transport.env_sealed(
                    device.chan.seal(body, topic=transport.aad_suffix(topic))))
            exchange()
        if i % 5 == 0:
            desired = turn(now, sign)
            if tracking and now >= 8:
                desired = -sign*max(0, round(400*(8.2-now)))
            if tracking in ("reverse", "turns"):
                # The negative case crosses to the left without a centre hold.
                desired = turn(now) if now < 4.2 else round(max(-60, min(0, (6-now)*400)))
                if sign < 0 and now >= 4:
                    desired = max(-60, round(80-(now-4)*400))
            if gap:
                # A gesture during the interruption, then a new centre hold.
                # Delay the original pair of turns until the recheck finishes.
                desired = 60 if 2.72 < now < 3.6 else turn(now-3., sign)
                if now >= 11:
                    desired = -sign*max(0, round(400*(11.2-now)))
            if recovery and now >= 4.5:
                # Stay centred after the interruption. The second turn
                # only begins at 7 s, well after the countdown resumes.
                desired = -sign*round(400*max(0, min(now-7, .2, 10.2-now)))
            if gap or recovery:
                fields = headset.ask(trial.prompt(now), now)[:-32].decode().split()
                data = packet(f"pose {fields[3]} {fields[4]} b{desired}:{monitor.number}")
                if i == gap_start + 25:
                    pending = data
                if i == gap_start + 35:
                    # The signature and round trip are valid, but this
                    # challenge predates expiry and must not restart the hold.
                    response = headset.read(pending, PEER, now)
                    assert response
                    trial.check_input_age(now)
                    trial.pose(*response)
                    if recovery:
                        assert trial.phase == "observe" and guard.control_enabled
                        assert trial.recovery.resumed is None
                        assert trial.prompt(now) == "boundedCenter"
                    else:
                        assert trial.input_recheck.resumed is None
                elif i <= gap_start or i >= gap_start + 40:
                    response = headset.read(data, PEER, now)
                    assert response
                    trial.check_input_age(now)
                    trial.pose(*response)
            else:
                trial.pose(now, desired)
        link.update(trial, now)
        assert link.core.ucp.hb_payload is None
        exchange()
        if gap and now <= 5.5:
            assert not frames and not link.issued and not guard.control_enabled
        if trial.phase == "done":
            break
    monkeypatch.setattr("time.sleep", lambda _: None)
    link.close()
    exchange()
    assert trial.phase == "done"
    if tracking in ("reverse", "turns"):
        assert trial.sides == ([1, -1] if sign > 0 else [1])
        assert trial.summary()["comparable"] == (sign > 0)
        assert [v for _, v in link.active_packets] == [18]*3 + ([-18]*3 if sign > 0 else [])
        assert len(link.neutral_edges) == len(trial.sides)
        if sign > 0:
            assert link.active_packets[3][0] - 1000*link.neutral_edges[0] >= 1800
    elif tracking == "left":
        assert trial.sides == [-1] and trial.position == -18
        assert len(link.neutral_edges) == 1
        active = [i for i, (_, raw) in enumerate(frames) if delta[raw]]
        assert active == list(range(active[0], active[0]+3))
        assert link.neutral_edges == [frames[active[-1]+1][0]]
        assert now - link.neutral_edges[0] >= .9
    elif tracking == "sweep":
        # After the smaller second excursion, a position already inside
        # the centre band must not provoke another corrective packet.
        assert trial.sides == [sign, -sign, -sign]
        assert trial.returns == 1 and abs(trial.position) <= 16
        assert all(step["frames"] <= 4 for step in trial.steps)
    elif tracking:
        assert trial.returns == 2
        assert trial.sides[0] == trial.sides[-1] == sign
    else:
        assert trial.sides == [sign, -sign]
    expected_topics = [transport.TOPIC_SEC_APP]*2
    if live:
        expected_topics.extend(["app/cmd/vt/status_req", "app/cmd/vt/req_iframe"])
        assert answers == [True, True]
    assert topics == expected_topics
    assert not device.creds and not device.prov
    assert frames[0][0] >= 2
    if tracking == "bounded":
        assert frames[0][0] >= 2.5 and frames[0][0] == guard.control_at
        assert all(delta[raw] == 0 for _, raw in frames[:6])
        if gap:
            assert trial.input_recheck.resumed == pytest.approx(2.9)
            assert trial.input_recheck.completed >= 4.6
            assert trial.deadline == pytest.approx(17.)
            assert frames[0][0] > 5.5
        if recovery:
            check = trial.recovery
            assert trial.active_cuts == 1 and trial.deadline == pytest.approx(17.)
            assert 4.645 <= check.expired < 4.675
            assert check.resumed == pytest.approx(4.7)
            assert check.settled_at > check.resumed
            assert check.settled_at + 1. <= check.completed < 7.
            assert check.pictures >= 3
            assert any(4.5 < t <= 4.575 and delta[raw]*sign < 0 for t, raw in frames)
            # Inspect the actual fake receiver, including the entire interval
            # after the countdown returns and before a new deliberate turn.
            held = [raw for t, raw in frames if 4.575 < t <= 7.]
            assert len(held) >= 90 and all(raw == link.frames[0] for raw in held)
            assert any(t > 7. and delta[raw]*sign < 0 for t, raw in frames)
    for way in (1, -1):
        sent = [t for t, raw in frames if delta[raw]*way > 0]
        if tracking in ("reverse", "turns"):
            assert len(sent) == (3 if way == 1 or sign > 0 else 0)
        elif tracking == "left":
            assert len(sent) == (3 if way == -1 else 0)
        elif tracking == "sweep":
            assert 1 <= len(sent) <= 8
        elif smooth:
            assert 8 < len(sent) <= 100
            assert max(abs(delta[raw]) for _, raw in frames) <= 6
        elif tracking:
            assert 8 < len(sent) <= 40
        else:
            assert 1 <= len(sent) <= 8 and max(sent)-min(sent) < .16
    assert all(f in link.frames.values() for _, f in frames)
    assert all(f == link.frames[0] for _, f in frames[-5:])
    assert len(frames) == sum(link.sent.values())
    assert link.active_packets == [[round(t*1000), delta[raw]*3] for t,raw in frames if delta[raw]]
    if tracking == "sweep":
        assert {v for _, v in link.active_packets} == {-18, 18}


def test_no_pulse_before_centre_or_on_repeated_same_side():
    for yaw in (lambda t: min(75, int(t*150)), lambda t: abs(turn(t)), lambda t: 50*int(t>2)):
        trial, guard = Trial(), Guard()
        for i in range(350):
            now = i*.02
            if i % 5 == 0:
                status(guard, now)
            trial.pose(now, yaw(now))
            trial.tick(now, guard)
            trial.command(now, guard)
        assert trial.sides in ([], [1])
        assert trial.counts[1] <= 8
        if yaw(2.1) != 0:
            assert not trial.sides


@pytest.mark.parametrize("fault", ["tracking", "stale", "release", "suspend", "radio", "jump"])
def test_fault_during_pulse(fault):
    trial, g = Trial(), Guard()
    for i in range(155):
        now = i*.02
        if i % 5 == 0:
            status(g, now)
        trial.pose(now, turn(now))
        trial.tick(now, g)
        if trial.command(now, g) == 1:
            break
    assert trial.counts[1] == 1
    with pytest.raises(Stop):
        if fault == "tracking":
            trial.pose(now+.02, None)
        if fault == "stale":
            trial.command(now+.06, g)
            trial.command(now+.12, g)
        if fault == "release":
            trial.pose(now+.03, 35)
            trial.command(now+.03, g)
        if fault == "suspend":
            trial.command(now+.09, g)
        if fault == "radio":
            g.sample(MODE, dict(MANUAL, is_locked=0), now+.01)
            trial.command(now+.02, g)
        if fault == "jump":
            trial.pose(now+.02, -100)
    assert trial.counts[1] <= 2


@pytest.mark.parametrize("result,ready", [(0, 0), (0, 1), (1, 0), (None, 0)])
def test_turns_waits_for_silent_camera_before_temporary_preview(monkeypatch, runtime, result, ready):
    from nebi.catalog.registry import CATALOG
    transport, media = runtime
    now = 0.
    monkeypatch.setattr("time.monotonic", lambda: now)
    guard, trial = SmoothGuard(Monitor()), LiveTurns()
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    to_device, to_app, requests = [], [], []
    link = FoldedLink(to_device.append, (private, pair_id, dev.public_key().public_bytes_raw()),
                      guard, transport, media, smooth=True, video=SimpleNamespace())
    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)
    original = device._sample

    def sample(topic, payload):
        if topic == transport.TOPIC_SEC_APP:
            return original(topic, payload)
        kind, body = transport.env_parse(payload)
        assert kind == "sealed"
        plain = device.chan.open(body, topic=transport.aad_suffix(topic))
        name = topic.removeprefix("app/cmd/vt/")
        msg = CATALOG.get_proto_class(topic.removeprefix("app")).FromString(plain)
        requests.append((now, name, msg.data.mode if name == "set_mode_req" else msg.data.version))
        if name == "req_iframe" or (name == "set_mode_req" and result is None):
            return
        reply = topic.removeprefix("app").removesuffix("_req") + "_rsp"
        rsp = CATALOG.get_proto_class(reply)()
        rsp.header.seq_num = msg.header.seq_num
        if name == "status_req":
            rsp.data.ready = ready
        else:
            rsp.data.ret_code = result
        dest = "device"+reply
        device._put(dest, transport.env_sealed(device.chan.seal(
            rsp.SerializeToString(), topic=transport.aad_suffix(dest))))

    device._sample = sample

    def exchange(closing=False):
        for _ in range(30):
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                data = to_app.pop(0)
                if not closing:
                    link.receive(data, now)
            if not to_device and not to_app:
                return
        pytest.fail("temporary camera handshake failed")

    exchange()
    for i in range(180):
        now = i/100
        if i % 10 == 0:
            status(guard, now)
        if not .88 <= now < 1.04:
            trial.pose(now, 0)
        if result == 1 and i == 121:
            with pytest.raises(Stop, match="declined"):
                link.update(trial, now)
            break
        link.update(trial, now)
        exchange()
    assert not link.issued and not guard.started and trial.setup_resets == 1
    assert not link.core.ucp.st.get("rc_hb_tx", 0)
    assert link.camera["preview_reply"] == result and link.camera["status_ready"] == ready
    assert [r for r in requests if r[1] != "req_iframe"] == [
        (0., "status_req", 1), (1.2, "set_mode_req", 1)]
    expected_keys = [.01, 1.51] if ready else [1.21] if result == 0 else []
    assert [t for t, name, _ in requests if name == "req_iframe"] == expected_keys
    link.close()
    exchange(closing=True)
    release = not ready and result != 1
    assert [v for _,name,v in requests if name == "set_mode_req"] == ([1,0] if release else [1])
    assert link.camera["release_requested"] == release


@pytest.mark.parametrize("bits,external,charging", [(0,0,0), (1,1,0), (3,1,1)])
def test_live_monitor_separates_charge_and_camera_headers(runtime, bits, external, charging):
    from benibridge.check_access import CAMERA
    guard = SmoothGuard(Monitor())
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    link = FoldedLink(lambda _: None, (private, os.urandom(16), dev.public_key().public_bytes_raw()),
                      guard, *runtime, smooth=True, video=SimpleNamespace())
    raw = encode(guard, POWER, dict(POWER_INFO, power_bits=bits))
    link.observe(POWER, raw)
    assert not link.camera_stats.power_samples  # unauthenticated
    link.core.state = "ready"
    link.core.ucp.connected = True
    link.received = 1.0
    link.observe(POWER, raw)
    camera = link.camera_stats.types[CAMERA]()
    camera.data.vt_width = 0
    camera.data.vt_height = 0
    camera.data.vt_frame_rate = 0
    link.observe(CAMERA, camera.SerializeToString())
    link.core.ucp.flag_counts = {0x05: 2, 0x14: 6, 0x0d: 8}
    stats = link.camera_stats.transport_summary(link.core.ucp)
    assert (stats["power_samples"], stats["external_samples"], stats["charging_samples"]) == (
        1, external, charging)
    assert stats["ranges_raw"]["vt_width"] == (0, 0)
    assert stats["video_headers"] == 2 and link.camera["segments"] == 0
    assert stats["rc_hb_tx"] == 0 and not link.issued
    link.close()


@pytest.mark.parametrize("reason,shown", [("Monitor decoder backlog", "Monitor decoder backlog"),
                                          ("PRIVATE", "Camera segment rejected")])
def test_video_callback_failure_reaches_report_without_raw_payload(runtime, reason, shown):
    def reject(*args, **kwargs):
        raise RuntimeError(reason)

    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    guard = SmoothGuard(Monitor())
    link = FoldedLink(lambda _: None, (private, os.urandom(16), dev.public_key().public_bytes_raw()),
                      guard, *runtime, smooth=True, video=SimpleNamespace(receive=reject))
    link.core.state = "ready"
    ucp = link.core.ucp
    ucp.connected = True
    packet = runtime[0].ucp_segment(b"PRIVATE", flags=5, sn=ucp.rcv_nxt, una=ucp.snd_nxt)
    with pytest.raises(Stop, match=shown):
        link.receive(packet, 1.)
    assert link.camera["receiver_error"] == shown and "PRIVATE" not in str(link.camera)
    assert ucp.st["deliver_err"] == 1 and not link.issued
    link.close()
