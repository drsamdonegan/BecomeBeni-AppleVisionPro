"""HEADDRIVE core: caps, the zeroing gate and the audited composer."""
import json
import time

import pytest

pytest.importorskip("nebi")

from benibridge import standing_headdrive as hd, standing_nod as nod
from test_standing_nod import runtime  # noqa: F401


def write(folder, **over):
    data = dict(complete=True, usable=True, largest_clean_offset=120, forward_sign=-1, cm_s_per_count=.25, dead_zone_counts=20,
                largest_offset=120, time=time.time(), report="Beni-drive-x.json")
    data.update(over)
    (folder / hd.DRIVE_CALIBRATION).write_text(json.dumps(data))


def test_no_drive_report_means_practice_only(tmp_path):
    caps = hd.load_caps(tmp_path)
    assert caps.practice and "Run DRIVE" in caps.why and caps.ch1_max == 120
    write(tmp_path, complete=False, usable=False)
    assert hd.load_caps(tmp_path).practice
    write(tmp_path, time=0.)
    assert not hd.load_caps(tmp_path).practice           # calibrations no longer expire


def test_caps_from_drive_and_turn1(tmp_path):
    write(tmp_path)
    caps = hd.load_caps(tmp_path)
    assert caps.ch0_max == 120 and caps.ch0_dead == 20 and caps.forward_sign == -1    # 30/0.25
    write(tmp_path, cm_s_per_count=1.)
    assert hd.load_caps(tmp_path).ch0_max == 30
    write(tmp_path, cm_s_per_count=.1)
    assert hd.load_caps(tmp_path).ch0_max == 120          # never beyond what DRIVE tested


def test_gate_zeroes_within_the_heartbeat(tmp_path):
    write(tmp_path)
    gate = hd.Gate(hd.load_caps(tmp_path))
    outs = [gate.drive(1. + i*.02, (1. + i*.02, 1000, 0, True, False))[:2] for i in range(30)]
    assert outs[0] == (-5, 0) and outs[-1] == (-120, 0)                    # forward sign -1
    assert all(abs(b[0]) - abs(a[0]) <= 5 for a, b in zip(outs, outs[1:]))  # zero to cap in 0.5 s
    assert next(i for i, o in enumerate(outs) if o == (-120, 0)) in (23, 24)
    assert gate.drive(1.6, (1.6, 500, 0, True, False))[:2] == (-70, 0)    # decreases at once
    assert gate.drive(1.62, (1.62, -500, 0, True, False))[:2] == (0, 0)   # reversal through zero
    assert gate.drive(1.64, (1.64, 1000, 0, False, False)) == (0, 0, "hands released")  # next word
    for now, cmd, problem, speed, why in (
            (1.3, (1., 1000, 0, True, False), None, None, "command late"),
            (1., (1., 1000, 0, False, False), None, None, "hands released"),
            (1., (1., 1000, 0, True, True), None, None, "headset stop"),
            (1., (1., 1000, 0, True, False), "Roll changed", None, "standing stop"),
            (1., (1., 1000, 0, True, False), None, 120, "speed"),
            (1., None, None, None, "no command")):
        assert gate.drive(now, cmd, problem, speed) == (0, 0, why)
    gate.travel = -2.1
    assert gate.drive(1., (1., 1000, 0, True, False))[2] == "leash"
    gate.travel, gate.path = 0., 15.1
    assert gate.drive(1., (1., 1000, 0, True, False))[2] == "path"
    gate.path = 0.
    gate.integrate(.1, -50.)
    gate.integrate(.1, 50.)
    assert gate.travel == pytest.approx(0.) and gate.path == pytest.approx(.1)


def test_practice_never_drives():
    gate = hd.Gate(hd.Caps(ch1_max=120, ch1_dead=25))
    assert gate.drive(1., (1., 1000, 1000, True, False)) == (0, 0, "practice only")


def test_composer_audits_every_word(runtime):  # noqa: F811
    _, media = runtime
    caps = hd.Caps(ch0_max=120, ch0_dead=20, ch1_max=120, ch1_dead=25)
    raw = hd.compose(media, -60, 40, 10, 4, caps, 60)
    hb = media.RcHeartbeat.unpack(raw)
    assert (hb.ch0, hb.ch1, hb.ch2, hb.ch3, hb.max_speed, hb.nav_flag) == (940, 1040, 1010, 35, 0, 1)
    for bad in ((121, 0, 0, 0), (0, 121, 0, 0), (0, 0, 61, 0), (0, 0, 0, 32)):
        with pytest.raises(nod.Stop):
            hd.compose(media, *bad, caps, 60)


def test_a_usable_drive_with_an_early_stop_still_drives(tmp_path):
    write(tmp_path, complete=False, usable=True, largest_clean_offset=40, cm_s_per_count=.25)
    caps = hd.load_caps(tmp_path)
    assert not caps.practice and caps.ch0_max == 40 and caps.top_cm_s == 10.
    write(tmp_path, complete=False, usable=False)
    assert hd.load_caps(tmp_path).practice


# ---- the live pieces with a fake robot and a fake headset ---------------------------------------
from benibridge import standing_turn as st, wire  # noqa: E402
from benibridge.safety import SafetyConfig, SafetyController  # noqa: E402
from test_standing_nod import BODY, MANUAL, feed  # noqa: E402

PEER = ("192.168.7.30", 50000)
HOLD = wire.FLAG_DEADMAN | wire.FLAG_POSE_GATE


class Sock:
    def __init__(self):
        self.out = []

    def sendto(self, data, peer):
        self.out.append((data, peer))


def control(seq, t, flags=wire.FLAG_POSE_GATE, throttle=0, yaw=0):
    return wire.Control(seq=seq, t_send_us=int(t*1e6), flags=flags, throttle=throttle, yaw=yaw).encode()


def headset():
    return hd.Headset(Sock(), SafetyController(SafetyConfig(speed_cap=1., yaw_cap=1.)), "192.168.7.19")


def test_headset_claims_only_on_a_neutral_packet_from_beni_wifi():
    h = headset()
    assert h.receive(control(1, 1., HOLD, 500), PEER, 1.) is None and h.peer is None
    assert h.receive(control(2, 1.01), ("10.0.0.5", 1), 1.01) is None and h.peer is None
    assert h.receive(control(3, 1.02), PEER, 1.02) is not None and h.peer == PEER
    other = ("192.168.7.31", 1)
    assert h.receive(control(1, 1.03), other, 1.03) is None and h.peer == PEER   # one headset


def test_hold_needs_the_pose_gate_and_a_fresh_command():
    h = headset()
    h.receive(control(1, 1.), PEER, 1.)
    h.receive(control(2, 1.02, HOLD, 600, -300), PEER, 1.02)
    t, thr, yaw, held, inhibit = h.command(1.03, True)
    assert (thr, yaw, held, inhibit) == (600, -300, True, False)
    h.receive(control(3, 1.04, wire.FLAG_DEADMAN, 600), PEER, 1.04)        # no pose gate bit
    assert h.command(1.05, True)[3] is False
    h.receive(control(4, 1.06), PEER, 1.06)
    h.receive(control(5, 1.08, HOLD, 600), PEER, 1.08)
    assert h.command(1.4, True)[1:3] == (0, 0)                              # watchdog after 150 ms


def drive_play(caps, commands, seconds=12, speed=lambda t, w: 0., picture=lambda t: True):
    """10 Hz status, 5 ms loop, steady pictures. commands(t) -> command or None."""
    watch, trial, sent = nod.Watch(), hd.HeadDrive(caps), []
    watch.travel_stop = False                     # as run() sets them
    watch.speed_limit = caps.top_cm_s + hd.TRAVELLING_EXTRA
    next_frame = 0.
    v = 0.
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now, dict(BODY, velocity=round(v)), MANUAL)
        if i % 3 == 0:
            trial.yaw.add(now, (0., 0., 0., .95) if picture(now) else None)
        trial.command = commands(now)
        trial.tick(now, watch)
        key = trial.request(now)
        if key is not None and now >= next_frame - 1e-9:
            sent.append((now, trial.phase, key))
            next_frame = now + nod.PERIOD if now - next_frame >= nod.PERIOD else next_frame + nod.PERIOD
            v = speed(now, key)
        if trial.phase == "done":
            break
    return trial, watch, sent


CAPS = hd.Caps(ch0_max=120, ch0_dead=20, forward_sign=-1, ch1_max=120, ch1_dead=25, cm_s_per_count=.25)


def test_release_gives_zero_in_the_very_next_word():
    def commands(t):
        return (t, 1000, 0, t < 8., False)
    trial, _, sent = drive_play(CAPS, commands)
    driving = [(t, key) for t, phase, key in sent if phase == "drive"]
    before = [key for t, key in driving if t < 8.]
    after = [key for t, key in driving if t >= 8.]
    assert before[-1][1] == -120 and after[0][1:3] == (0, 0)               # forward sign -1
    assert all(key[1:] == (0, 0, 0) for key in after)


def test_stale_commands_and_practice_never_drive():
    trial, _, sent = drive_play(CAPS, lambda t: (t - .3, 1000, 0, True, False))
    assert all(key[1:] == (0, 0, 0) for _, _, key in sent) and "command late" in trial.gate_.zeroed
    trial, _, sent = drive_play(hd.Caps(ch1_max=120, ch1_dead=25), lambda t: (t, 1000, 1000, True, False))
    assert all(key[1:] == (0, 0, 0) for _, _, key in sent) and "practice only" in trial.gate_.zeroed


def test_leash_stops_the_run():
    trial, _, sent = drive_play(CAPS, lambda t: (t, 1000, 0, True, False), seconds=40,
                                speed=lambda t, key: -key[1]*.25)          # 30 cm/s when held
    assert trial.reason and "Leash" in trial.reason
    assert sent[-1][2][1:] == (0, 0, 0)


def test_picture_loss_zeroes_the_wheels():
    trial, _, sent = drive_play(CAPS, lambda t: (t, 1000, 0, True, False),
                                picture=lambda t: not 6. < t < 7.)
    lost = [key for t, phase, key in sent if 6.4 < t < 7. and phase == "drive"]
    assert lost and all(key[1:3] == (0, 0) for key in lost)


def test_words_are_audited_and_tilt_look_are_refused_for_now(runtime, tmp_path):  # noqa: F811
    _, media = runtime
    words = hd.Words(media, CAPS)
    hb = media.RcHeartbeat.unpack(words[(st.NEUTRAL, -120, 60, 0)])
    assert (hb.ch0, hb.ch1, hb.ch2) == (880, 1060, 1000)
    assert words.get((st.NEUTRAL, 130, 0, 0)) is None and words.get((st.NEUTRAL, 0, 0, 2)) is None
    for line in ("HEADDRIVE TILT", "HEADDRIVE LOOK", "HEADDRIVE LEASH=9", "HEADDRIVE FAST"):
        with pytest.raises(nod.Stop):
            hd.run(tmp_path, line)


class FullSock(Sock):
    """macOS's default 9216-byte UDP send buffer on Wi-Fi: refuses once a burst passes it."""

    def __init__(self, limit=9216):
        super().__init__()
        self.limit, self.burst = limit, 0

    def sendto(self, data, peer):
        if self.burst + len(data) > self.limit:
            raise BlockingIOError(35, "No buffer space")
        self.burst += len(data)
        super().sendto(data, peer)


class Core:
    def __init__(self):
        self.keys = 0

    def key_picture(self):
        self.keys += 1


def key_unit(size):
    sets = b"".join(b"\x00\x00\x00\x01" + bytes([t << 1, 1]) + b"p" for t in (32, 33, 34))
    return sets + b"\x00\x00\x00\x01\x26\x01" + b"k"*size      # VPS SPS PPS IDR


def delta_unit(size):
    return b"\x00\x00\x00\x01\x02\x01" + b"d"*size      # TRAIL_R


def test_a_cut_keyframe_skips_to_the_next_and_asks_for_one():
    h = headset()
    h.sock = FullSock()
    h.receive(control(1, 1.), PEER, 1.)
    core, at = Core(), -1.
    at = h.ask_key(1., core, at)
    assert core.keys == 1                                     # asked on the claim
    h.video(key_unit(150_000), 1.)
    assert h.counts["frames_cut"] == 1 and not h.key_sent
    h.sock.burst = 0
    h.video(delta_unit(3000), 1.02)                         # undecodable: not sent
    assert h.counts["frames"] == 0
    assert h.ask_key(1.1, core, at) == at and core.keys == 1  # at most every 0.25 s
    at = h.ask_key(1.3, core, at)
    assert core.keys == 2
    h.sock = Sock()
    h.video(key_unit(150_000), 1.4)
    h.video(delta_unit(3000), 1.42)
    assert h.counts["frames"] == 2


def test_the_headset_asking_for_a_keyframe_is_answered():
    h = headset()
    h.receive(control(1, 1.), PEER, 1.)
    core = Core()
    at = h.ask_key(1., core, -1.)
    h.receive(control(2, 1.5, wire.FLAG_POSE_GATE | wire.FLAG_REQUEST_KEYFRAME), PEER, 1.5)
    h.ask_key(1.5, core, at)
    assert core.keys == 2 and h.counts["key_requests"] == 1


def test_the_send_buffer_holds_a_whole_keyframe():
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, hd.SEND_BUFFER)
        assert s.getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF) >= 151_589 + 127*40


def test_turn_cap_comes_from_turn1s_curve(tmp_path):
    from benibridge import standing_turnrate as tr
    write(tmp_path)
    (tmp_path / tr.TURN_CALIBRATION).write_text(json.dumps(dict(
        usable=True, curve=[[80, 5.], [160, 13.], [280, 25.], [400, 37.], [560, 52.]],
        dead_zone_counts=30, sign=1, verified_cap=560, time=time.time())))
    caps = hd.load_caps(tmp_path)
    assert caps.ch1_max == 486 and caps.top_deg_s == pytest.approx(45., abs=.2)
    assert caps.ch1(1000) == 486 and caps.ch1(-500) < 0
    assert abs(caps.ch1(500)) == pytest.approx(tr.counts_for(caps.curve, 30, caps.top_deg_s*.5**hd.TURN_EXPO), abs=2)
    assert 45*.5**hd.TURN_EXPO > 29                     # half stick: about two thirds of the top
    (tmp_path / tr.TURN_CALIBRATION).write_text(json.dumps(dict(
        usable=True, curve=[[80, 5.], [160, 13.]], dead_zone_counts=30, sign=1, verified_cap=160,
        time=time.time())))
    assert hd.load_caps(tmp_path).ch1_max == 160             # never past the verified cap


def test_a_one_second_drive_aims_for_30_cm_s_within_its_clean_offset(tmp_path):
    write(tmp_path, pulse_s=1., fit_dead_counts=20., cm_s_per_count=.12, largest_clean_offset=320,
          dead_zone_counts=80)
    caps = hd.load_caps(tmp_path)
    assert caps.ch0_max == 270 and caps.top_cm_s == pytest.approx(30., abs=.2)
    assert caps.ch0_dead == 62                                # about 5 cm/s at the smallest throttle
    write(tmp_path, pulse_s=1., fit_dead_counts=20., cm_s_per_count=.12, largest_clean_offset=160)
    assert hd.load_caps(tmp_path).ch0_max == 160             # never past the largest clean offset


class FakeEncoded:
    def __init__(self, data, rx):
        self.data, self.width, self.height, self.bridge_rx_us = data, 512, 384, rx


class FakeEncoder:
    def __init__(self):
        self.n = 0

    def encode(self, frame, rx):
        self.n += 1
        return FakeEncoded(key_unit(100) + bytes([self.n % 256]), rx)


def test_pictures_are_re_encoded_standalone_at_24_a_second_and_never_stale():
    pics = hd.Pictures(encoder=FakeEncoder(), decoder=lambda data: [data])
    try:
        start, got = time.monotonic(), []
        while time.monotonic() - start < 1.:
            pics.feed(delta_unit(500), time.time_ns()//1000)
            time.sleep(1/60)
            got += pics.ready()                   # the control loop drains it every pass
        time.sleep(.05)
        got += pics.ready()
    finally:
        pics.close()
    assert 18 <= len(got) <= 26 and pics.size == (512, 384)
    assert all(is_key(d) for d, _ in got)
    pics = hd.Pictures(encoder=FakeEncoder(), decoder=lambda data: [data])
    try:
        pics.feed(delta_unit(500), time.time_ns()//1000 - 300_000)   # 0.3 s old already
        time.sleep(.1)
        assert pics.ready() == [] and pics.counts["too_old"] == 1
    finally:
        pics.close()


def is_key(data):
    from benibridge.h265 import is_keyframe
    return is_keyframe(data)


def test_real_encoder_makes_standalone_keyframes_from_a_recorded_beni_stream():
    pytest.importorskip("av")
    import av
    from benibridge.robot_link.resilient import PictureEncoder
    enc = PictureEncoder()
    frame = av.VideoFrame(384, 288, "yuv420p")
    for plane in frame.planes:
        plane.update(bytes(plane.buffer_size))
    out = enc.encode(frame, 123)
    assert is_key(out.data) and (out.width, out.height) == (384, 288) and out.bridge_rx_us == 123


def test_replay_accepts_a_headset_on_home_wifi_but_headdrive_does_not():
    h = headset()
    assert h.receive(control(1, 1.), ("192.168.1.40", 5000), 1.) is None
    h = hd.Headset(Sock(), SafetyController(SafetyConfig(speed_cap=1., yaw_cap=1.)), "192.168.1.10",
                   network="private")
    assert h.receive(control(1, 1.), ("192.168.1.40", 5000), 1.) is not None
    assert h.receive(control(1, 1.), ("8.8.8.8", 5000), 1.) is None


def test_backward_only_drive_keeps_forward_at_zero_and_no_drive_turns_on_the_spot(tmp_path):
    import json as js
    now = time.time()
    (tmp_path / "turn-calibration.json").write_text(js.dumps(dict(
        curve=[[40, 3.2], [80, 7.9], [200, 28.], [400, 29.9]], dead_zone_counts=25, sign=1,
        verified_cap=400, usable=True, time=now)))
    caps = hd.load_caps(tmp_path, now)
    assert caps.turn_only and not caps.practice and "TURNING ONLY" in caps.why
    (tmp_path / "drive-calibration.json").write_text(js.dumps(dict(
        usable=True, cm_s_per_count=.1, forward_sign=1, dead_zone_counts=40, largest_clean_offset=160,
        fit_dead_counts=20, pulse_s=1., moving_stick=[-1], time=now, report="r")))
    caps = hd.load_caps(tmp_path, now)
    assert caps.sticks == (1, -1) and caps.ch0_max > 0 and caps.assumed == "forward"
    assert "Forward ASSUMED" in caps.why


def test_the_21_25_drive_file_gives_16_cm_s_at_120_not_8(tmp_path):
    import json as js
    rows = [("+40", -5), ("-40", -12.), ("+80", 0), ("-80", -9.), ("+120", -1), ("-120", -16),
            ("+160", 0), ("-160", -19.)]
    pulses = [dict(pulse=n, offset=int(n), steady_cm_s=v) for n, v in rows]
    (tmp_path / "drive-calibration.json").write_text(js.dumps(dict(
        usable=True, cm_s_per_count=.07, forward_sign=1, dead_zone_counts=40, largest_clean_offset=120,
        fit_dead_counts=-100., pulse_s=1., moving_stick=[-1], pulses=pulses, time=time.time(), report="r")))
    caps = hd.load_caps(tmp_path)
    assert caps.ch0_max == 120 and 15 <= caps.top_cm_s <= 17 and "short of 30" in caps.why


def test_drive_response_says_when_forward_did_not_move():
    log = [(i*.02, (100 if i < 100 else -100, 0), None) for i in range(200)]
    rows = [(i*.1, 0, 0, 0, 0 if i < 20 else -12) for i in range(40)]
    r = hd.drive_response(log, rows, 40, forward_sign=1)
    assert r["forward"]["verdict"] == "did not move" and r["backward"]["verdict"] == "moved"
