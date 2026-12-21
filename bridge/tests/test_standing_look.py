"""Headset look: the view's pitch follow plus turning a standing Beni on its wheels. All fakes."""
import hmac
import os
import uuid

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import pan_trial, standing_follow as follow, standing_look as look
from benibridge import standing_nod as nod, standing_view as view
from benibridge.feedback import MODE, POWER, ROBOT
from test_standing_follow import KEY, ramp, sign
from test_standing_nod import BODY, MANUAL, POWER_INFO, encode, runtime  # noqa: F401
from test_standing_view import FakeVideo, Sock, check

PX = look.PX_PER_DEG if hasattr(look, "PX_PER_DEG") else 3.724


# ---- prompt ------------------------------------------------------------------------------------
def test_prompt_defaults_and_settings():
    long, lead, gain, lag, focal, cal, turning, kp, top = look.parse("HEADLOOK")
    assert (long, lead, gain, lag, focal, turning, kp, top) == (
        False, follow.LEAD, follow.GAIN, view.VIDEO_LAG, view.FOCAL, True, look.KP, look.RATE_MAX)
    assert cal.as_dict() == look.Calibration().as_dict() and cal.channel == 2
    long, lead, gain, lag, focal, cal, turning, kp, top = look.parse(
        "headlook long 0.1 0.9 0.25 220 ch1 rate=0.2 dead=10 min=30 sign=-1 delay=0.2 kp=1.5 max=20")
    assert (long, lead, gain, lag, focal, kp, top) == (True, .1, .9, .25, 220., 1.5, 20.)
    assert (cal.channel, cal.deg_s_per_count, cal.dead_counts, cal.min_counts, cal.sign, cal.delay) \
        == (1, .2, 10, 30, -1, .2)
    assert look.parse("HEADLOOK NOTURN")[6] is False


@pytest.mark.parametrize("text", ["", "HEADVIEW", "HEADLOOK RATE=x", "HEADLOOK RATE=2", "HEADLOOK SIGN=0",
                                  "HEADLOOK MIN=10 DEAD=20", "HEADLOOK MAX=80", "HEADLOOK KP=9",
                                  "HEADLOOK SPEED=3", "HEADLOOK CH3", "HEADLOOK 0.4"])
def test_prompt_refuses(text):
    with pytest.raises(look.Stop):
        look.parse(text)


# ---- calibration and allowlist -------------------------------------------------------------------
def test_calibration_offsets_rate_and_counts():
    cal = look.Calibration()
    offsets = cal.offsets()
    assert offsets[0] == 0 and min(o for o in offsets if o > 0) == 40 and max(offsets) == 160
    assert all(o % 10 == 0 for o in offsets) and len(offsets) == 27
    assert cal.rate(0) == 0 and cal.rate(20) == 0 and cal.rate(120) == pytest.approx(10.)
    assert cal.rate(-120) == pytest.approx(-10.)
    assert cal.counts(0) == 0 and cal.counts(.1) == 40 and cal.counts(-10) == -120
    assert cal.counts(30) == 160 and cal.counts(-100) == -160      # never beyond TURN's largest
    flipped = look.Calibration(sign=-1)
    assert flipped.counts(10) == -120 and flipped.rate(-120) == pytest.approx(10.)
    with pytest.raises(ValueError):
        look.Calibration(min_counts=200)


@pytest.mark.parametrize("channel", [1, 2])
def test_allowlist_varies_only_pitch_and_the_one_turn_channel(runtime, channel):  # noqa: F811
    _, media = runtime
    cal = look.Calibration(channel=channel)
    frames = look.look_words(media, channel, cal.offsets())
    tuples = {k: v for k, v in frames.items() if isinstance(k, tuple)}
    assert len(tuples) == 63*27
    pitch = nod.words(media, follow.FOLLOW_STEPS)
    for (k, off), raw in tuples.items():
        hb = media.RcHeartbeat.unpack(raw)
        assert hb.ch0 == 1000 and hb.ch3 == nod.CENTRE + k
        assert getattr(hb, f"ch{channel}") == 1000 + off and getattr(hb, f"ch{3-channel}") == 1000
        assert not any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                        hb.third_person_mode, hb.no_liveview, hb.max_speed))
        if off == 0:
            assert raw == pitch[k]                 # the standing tests' own words
    assert all(frames[k] == pitch[k] for k in range(-31, 32))
    assert len(look.look_words(media, channel, (0,))) == 63*2


def test_allowlist_refuses_an_unknown_channel(runtime):  # noqa: F811
    with pytest.raises(look.Stop):
        look.look_words(runtime[1], 0, (0,))


# ---- headset answers -----------------------------------------------------------------------------
def answer(hs, text, sid, peer=("192.168.7.40", 5000), now=1.):
    ask = hs.ask("lookFollow", now).decode("ascii", "replace")[:-32]
    n, token = ask.split(" ")[3:5]
    return hs.read(sign(f"pan1 {sid} pose {n} {token} {text}".encode()), peer, now+.01)


def test_headset_look_answers():
    hs = pan_trial.Headset(KEY, look=True)
    sid = str(uuid.uuid4())
    hs.read(sign(f"pan1 {sid} hello".encode()), ("192.168.7.40", 5000), 0.)
    assert answer(hs, "lwait", sid) == (1., None)
    assert answer(hs, "l12:-345", sid, now=2.) == (2., (12, -345))
    assert answer(hs, "l-250:900", sid, now=3.) == (3., (-250, 900))
    assert answer(hs, "lhold", sid, now=4.) == (4., "hold")
    for bad in ("l12", "l1:901", "l251:0", "l1:2:3", "lx:1"):
        with pytest.raises(pan_trial.Stop):
            answer(hs, bad, sid, now=5.)
    with pytest.raises(pan_trial.Stop):
        answer(hs, "n12", sid, now=6.)             # Beni Nod answering Headset Look
    with pytest.raises(ValueError):
        pan_trial.Headset(KEY, look=True, nod=True)


# ---- controller ----------------------------------------------------------------------------------
class Pictures(look.LookYaw):
    """A picture yaw held at a value, measured just now."""

    def __init__(self, value=0., at=0.):
        super().__init__()
        self.value, self.last_good = value, at


def test_dead_band_hysteresis_clamp_and_slew():
    cal = look.Calibration()
    c = look.TurnControl(cal)
    yaw = Pictures()
    assert c.step(0., 2.9, yaw, True) == 0 and not c.turning            # inside 3 deg
    t = .02
    seen = []
    for i in range(10):
        yaw.last_good = t
        seen.append(c.step(t, 40., yaw, True))
        t += .02
    # 40 deg error asks 80 deg/s, clamped to 30: 320 counts, capped at 160. From centre straight
    # to the smallest turning offset, then 20 counts a heartbeat.
    assert seen[:7] == [40, 60, 80, 100, 120, 140, 160] and seen[-1] == 160 and c.entries == 1
    assert c.step(t, 40., yaw, True) == 160                             # same heartbeat: no change
    yaw.value = 39.                                                     # error 1: inside 1.5 deg
    assert c.step(t+.02, 40., yaw, True) == 0 and not c.turning
    yaw.value = 37.5                                                    # error 2.5: stays centred
    assert c.step(t+.04, 40., yaw, True) == 0


def test_reversing_goes_through_centre_and_shrinking_is_immediate():
    c = look.TurnControl(look.Calibration(slew_counts=200))
    c.estimate = lambda yaw, now: yaw.value          # the picture alone, for this test
    yaw = Pictures()
    assert c.step(0., 20., yaw, True) == 160
    yaw.value, yaw.last_good = 17.5, .02             # error 2.5: 10 deg/s at KP 4, 120 counts
    assert c.step(.02, 20., yaw, True) == 120
    yaw.value, yaw.last_good = 30., .04              # error -10: reversing centres first
    assert c.step(.04, 20., yaw, True) == 0
    yaw.last_good = .06
    assert c.step(.06, 20., yaw, True) == -160      # 20 deg/s: capped


def test_estimate_adds_the_turn_the_picture_cannot_show_yet():
    cal = look.Calibration()
    c = look.TurnControl(cal)
    c.log = [(0., 0), (1., 120)]                                        # 10 deg/s from 1 s
    yaw = Pictures(value=2., at=2.)
    # Picture content is from 2 - 0.21; requests act 0.15 s later: everything since 1.64 s counts.
    assert c.estimate(yaw, 2.) == pytest.approx(2. + 10*(2.-1.64))
    assert c.pending(0., .5) == 0


def test_blind_and_disallowed_centre_at_once():
    c = look.TurnControl(look.Calibration())
    yaw = Pictures()
    assert c.step(0., 30., yaw, True) == 40
    assert c.step(.31, 30., yaw, True) == 0 and c.blind_holds == 1      # no picture for 0.31 s
    assert c.step(.33, 30., yaw, True) == 0 and c.blind_holds == 1
    yaw.last_good = .34
    assert c.step(.35, 30., yaw, True) == 40
    assert c.step(.351, 30., yaw, False) == 0                           # not allowed: no wait
    assert look.TurnControl(look.Calibration(), enabled=False).step(0., 30., yaw, True) == 0


# ---- stops ---------------------------------------------------------------------------------------
class Rows:
    def __init__(self):
        self.rows = [(0., "follow", 4, 3, 0, -20, 0, 0, 16, 1.0, 0.5)]

    def move(self, metres):
        r = self.rows[-1]
        self.rows.append(r[:9] + (r[9]+metres, r[10]+metres))


def following(yaw_value=0.):
    trial = look.LookFollow(lead=0.)
    trial.phase, trial.started, trial.began = "follow", 0., 0.
    trial.yaw.value, trial.yaw.last_good = yaw_value, 0.
    return trial


def test_camera_yaw_beyond_90_degrees_stops():
    trial = following(91.)
    trial._turn_stops(1., Rows())
    assert trial.phase == "settle" and "90" in trial.reason and trial.offset == 0
    assert trial.stop_values["yaw_deg"] == 91.


def test_still_turning_after_centring_stops():
    trial = following()
    trial.turn.centred_at = 1.
    trial.yaw.series = [(1.6, 0., 0, 0, 1), (1.8, 2., 0, 0, 1)]         # 10 deg/s
    trial.yaw.last_good = 1.8
    trial._turn_stops(1.7, Rows())
    assert trial.reason is None
    trial._turn_stops(1.81, Rows())
    assert trial.phase == "settle" and trial.reason.startswith("Still turning")


def test_distance_without_turn_stops():
    trial, rows = following(), Rows()
    trial.turn.offset = 80
    trial.yaw.last_good = 1.
    trial._turn_stops(1., rows)
    rows.move(.04)
    trial.yaw.last_good = 1.2
    trial._turn_stops(1.2, rows)
    assert trial.reason is None
    rows.move(.03)
    trial._turn_stops(1.3, rows)                    # picture 0.1 s old: still fresh
    assert trial.reason == "Beni moved instead of turning"


def test_a_held_picture_never_says_the_body_did_not_turn():
    trial, rows = following(), Rows()
    trial.turn.offset = 80
    trial._turn_stops(1., rows)
    rows.move(.2)
    trial._turn_stops(1.5, rows)                    # newest picture yaw from 0 s: too old
    assert trial.reason is None


def test_distance_with_a_real_turn_does_not_stop():
    trial, rows = following(), Rows()
    trial.turn.offset = 80
    trial._turn_stops(1., rows)
    rows.move(.2)
    trial.yaw.value = 15.
    trial._turn_stops(1.5, rows)
    assert trial.reason is None


# ---- tag v2 --------------------------------------------------------------------------------------
class Handset:
    def __init__(self):
        self.key, self.sid, self.peer = KEY, str(uuid.uuid4()), ("192.168.7.40", 5000)


def test_tag_v2_bytes():
    hs, sock = Handset(), Sock()
    sender = look.LookSender(hs, 213.4)
    assert sender.send_look(sock, b"j"*2000, 1., -345, 1234, True, 1.02)
    body = check(hs, sock.sent[0][0])
    assert len(body) == 23 and len(sock.sent[0][0]) == 55
    assert look.TAG.unpack(body) == (b"bpt2", 1, -345, 1234, 1020, 2134, look.FLAG_YAW_HELD)
    assert [p[:4] for p, _ in sock.sent[1:]] == [b"bpv1", b"bpv1"]
    sender.send_look(sock, b"j"*10, 1.1, 0, -99999, False, 1.1)
    assert look.TAG.unpack(check(hs, sock.sent[3][0]))[3] == -18000
    sender.notice(sock, 2.)
    assert look.TAG.unpack(check(hs, sock.sent[-1][0]))[6] == look.FLAG_NO_PICTURE
    assert sender.yaw_tags == [1234, -18000] and sender.held == 1


# ---- the whole runner with a fake Beni that turns -------------------------------------------------
class LookHeadset:
    def __init__(self, pitch, yaw):
        self.sid, self.pitch, self.yaw = str(uuid.uuid4()), pitch, yaw
        self.active, self.phases, self.peer = False, [], ("192.168.7.40", 5000)

    def hello(self):
        return sign(f"pan1 {self.sid} hello".encode())

    def answer(self, packet, now):
        assert hmac.compare_digest(packet[-32:], hmac.digest(KEY, packet[:-32], "sha256"))
        _, sid, verb, n, token, phase = packet[:-32].decode().split(" ")
        self.phases.append(phase)
        if phase in ("lookDone", "halt"):
            return sign(f"pan1 {self.sid} stop".encode())
        if phase == "lookWait" and now > .5:
            self.active = True
        value = f"l{self.pitch(now)}:{self.yaw(now)}" if self.active else "lwait"
        return sign(f"pan1 {self.sid} pose {n} {token} {value}".encode())


class TurningVideo(FakeVideo):
    """Pictures every 16 ms whose shift is the fake Beni's turn, measured into the trial's yaw."""

    def __init__(self, beni, trial):
        super().__init__(every=.016)
        self.beni, self.trial, self.seen = beni, trial, 0.

    def newest(self):
        picture = super().newest()
        if picture is None:
            return None
        arrived, jpeg = picture
        now_yaw = self.beni.yaw(arrived - look.PICTURE_AGE)
        dx = -(now_yaw - self.seen)*3.724
        self.seen = now_yaw
        return arrived, jpeg, self.trial.yaw.add(arrived, (dx, 0., 0., .95))


class Beni:
    """Turns at the calibration's model rate for each heartbeat it received, after the delay."""

    def __init__(self, cal):
        self.cal, self.beats = cal, []

    def yaw(self, t):
        return sum(self.cal.rate(off)*.02 for at, off in self.beats if at + self.cal.delay <= t)


def drive_look(runtime, monkeypatch, head_yaw, seconds=16., channel=2, plain=False, length=6.):  # noqa: F811
    clock = [0.]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    monkeypatch.setattr("time.sleep", lambda _: None)
    transport, media = runtime
    to_app, to_device, frames = [], [], []
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    cal = look.Calibration(channel=channel)
    watch = nod.Watch()
    trial = follow.Follow(length) if plain else look.LookFollow(length, cal=cal)
    beni = Beni(cal)
    holder = {}
    allowed_words = look.look_words(media, channel, cal.offsets())
    keyed = {raw: key for key, raw in allowed_words.items() if isinstance(key, tuple)}

    def make_link():
        identity = (private, pair_id, dev.public_key().public_bytes_raw())
        if plain:
            holder["link"] = view.ViewLink(to_device.append, identity, watch, transport, media, video)
        else:
            holder["link"] = look.LookLink(to_device.append, identity, watch, transport, media, video,
                                           allowed_words, lambda: trial.offset)
        return holder["link"]

    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)

    def heard(raw):
        if len(raw) == 8:
            frames.append((clock[0], raw))
            beni.beats.append((clock[0], keyed[raw][1]))
    device.ucp.on_hb = heard
    headset = LookHeadset(ramp([(0, 0), (6.5, 0), (7, 80), (9, -80), (60, -80)]), head_yaw)
    if plain:
        video = FakeVideo()
        handset = pan_trial.Headset(KEY, nod=True)
        runner = view.ViewRunner(handset, trial, watch, Sock(), make_link, video, .21, 213.4)
    else:
        video = TurningVideo(beni, trial)
        handset = pan_trial.Headset(KEY, look=True)
        runner = look.LookRunner(handset, trial, watch, Sock(), make_link, video, .21, 213.4)

    if plain:                                    # Beni Nod's answers: the same pitch, no yaw
        pitch = headset.pitch

        def nod_answer(packet, now):
            _, sid, verb, n, token, phase = packet[:-32].decode().split(" ")
            if phase in ("nodDone", "halt"):
                return sign(f"pan1 {headset.sid} stop".encode())
            if phase == "nodWait" and now > .5:
                headset.active = True
            value = f"n{pitch(now)}" if headset.active else "nwait"
            return sign(f"pan1 {headset.sid} pose {n} {token} {value}".encode())
        headset.answer = nod_answer

    def exchange():
        for _ in range(35):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                runner.robot(to_app.pop(0), clock[0])

    runner.head(headset.hello(), headset.peer, 0.)
    for i in range(int(seconds*200)):
        now = clock[0] = i*.005
        video.now = now
        if "link" in holder and i % 20 == 0:
            late = [keyed[raw][0] for t, raw in frames if now-t >= .1]
            k = late[-1] if late else 0
            for topic, fields in ((ROBOT, dict(BODY, pitch_angle=-10-4*k)), (MODE, MANUAL),
                                  (POWER, POWER_INFO)):
                device._put(topic, transport.env_sealed(
                    device.chan.seal(encode(topic, fields), topic=transport.aad_suffix(topic))))
        exchange()
        packet = runner.step(now)
        exchange()
        if packet is not None:
            runner.head(headset.answer(packet, now), headset.peer, now+.004)
        if trial.phase == "done":
            break
    runner.close()
    beats = [(round(t, 3), keyed[raw]) for t, raw in frames]
    return beats, runner, trial, beni, handset


def test_inside_the_dead_band_heartbeats_match_the_view_runner(runtime, monkeypatch):  # noqa: F811
    plain, _, plain_trial, _, _ = drive_look(runtime, monkeypatch, lambda t: 0, plain=True)
    beats, runner, trial, beni, _ = drive_look(runtime, monkeypatch,
                                               ramp([(0, 0), (8, 0), (9, 25), (10, -25), (60, 0)]))
    assert [b for b in beats] == plain and trial.events == plain_trial.events
    assert trial.complete and all(off == 0 for _, (_, off) in beats)
    assert set(runner.link.turn_sent) == {0}
    assert trial.turn.entries == 0


@pytest.mark.parametrize("channel", [1, 2])
def test_head_turn_turns_beni_and_the_camera_yaw_follows(runtime, monkeypatch, channel):  # noqa: F811
    beats, runner, trial, beni, handset = drive_look(
        runtime, monkeypatch, ramp([(0, 0), (7, 0), (7.5, 200), (12, 200), (12.5, 0), (60, 0)]),
        seconds=22., channel=channel, length=12.)
    offsets = {off for _, (_, off) in beats}
    assert offsets - {0} and offsets <= set(look.Calibration().offsets())
    assert trial.turn.entries >= 2                        # right, then back
    turned = [v for t, v, *_ in trial.yaw.series if 9 <= t <= 12]
    assert turned and max(turned) == pytest.approx(20., abs=look.START_DEG)
    end = [v for t, v, *_ in trial.yaw.series if 15 <= t <= 16]
    assert end and abs(end[-1]) <= look.START_DEG
    after = [off for t, (_, off) in beats if t >= trial.follow_end]
    assert after and all(off == 0 for off in after)       # end and close: no turn
    tags = [look.TAG.unpack(check(handset, p)) for p, _ in runner.sock.sent if p[:4] == b"bpt2"]
    assert tags and max(t[3] for t in tags) > 1000         # the panel turned with Beni
    assert all(p[:4] in (b"bpt2", b"bpv1") for p, _ in runner.sock.sent)


def test_stop_in_terminal_centres_the_turn_at_once(runtime, monkeypatch):  # noqa: F811
    original = look.LookFollow._turn_stops

    def stop_at_9(self, now, watch):
        if now >= 9. and self.reason is None:
            self.halt(now, "Stopped in Terminal")
        return original(self, now, watch)
    monkeypatch.setattr(look.LookFollow, "_turn_stops", stop_at_9)
    beats, runner, trial, beni, _ = drive_look(
        runtime, monkeypatch, ramp([(0, 0), (7, 0), (7.5, 300), (60, 300)]))
    turning = [t for t, (_, off) in beats if off]
    assert turning and max(turning) < 9.02
    assert trial.reason == "Stopped in Terminal"


def test_report_has_yaw_tracking_and_turn_statistics(runtime, monkeypatch):  # noqa: F811
    beats, runner, trial, beni, _ = drive_look(
        runtime, monkeypatch, ramp([(0, 0), (7, 0), (7.5, 200), (10, 200), (11, -200), (14, 0), (60, 0)]),
        seconds=22., length=12.)
    report = look.look_report(runner, trial)
    assert report["turn"]["dead_band_entries"] >= 2 and report["turn"]["seconds_turning"] > 1
    assert set(report["turn"]["offsets_sent"]) - {"0"}
    track = report["yaw_tracking"]
    assert track["correlation"] > .8 and 0 <= track["best_lag_ms"] <= 1500
    assert report["camera_yaw"]["max"] > 10 and report["tag_yaw_hundredths"]["max"] > 1000


def test_look_view_hooks(tmp_path, runtime):  # noqa: F811
    v = look.LookView(tmp_path)
    assert v.parse("HEADLOOK CH1 MIN=50") == (False, follow.LEAD, follow.GAIN)
    v.audit(runtime[1])
    assert len([k for k in v.frames if isinstance(k, tuple)]) == 63*25
    assert v.make_headset(KEY).prefix == "l"
    trial = v.make_trial(.1, 1.)
    assert isinstance(trial, look.LookFollow) and trial.cal.channel == 1 and trial.prompt() == "lookWait"
    v.parse("HEADLOOK NOTURN")
    v.audit(runtime[1])
    assert {k[1] for k in v.frames if isinstance(k, tuple)} == {0}
    assert v.prefix == "Beni-headlook-" and "off (NOTURN)" in v.settings()


# ---- decoder: each JPEG carries its own shift ------------------------------------------------------
def test_worker_with_jpeg_and_shift_measures_every_jpeg_picture():
    pytest.importorskip("av")
    import io
    import struct
    from benibridge import video_measure as vm
    from test_standing_turn import hevc_pan
    xs = [0]*10 + [5*i for i in range(1, 21)] + [100]*10
    units = hevc_pan(xs)
    src = io.BytesIO(b"".join(struct.pack(">I", len(u)) + u for u in units))
    dst = io.BytesIO()
    clock = iter(i*.01 for i in range(100000))
    vm._worker(src, dst, jpeg=True, shift=True, clock=lambda: next(clock))
    out, i, total, jpegs, shifts, refs = dst.getvalue(), 0, 0., 0, 0, 0
    while i < len(out):
        code = out[i]
        if code == vm.PICTURE_SHIFT:
            record = vm.SHIFT_RECORD.unpack(out[i+1:i+17])
            length, = struct.unpack(">I", out[i+17:i+21])
            assert out[i+21:i+23] == b"\xff\xd8"
            i += 21 + length
            jpegs += 1
            if record[0] == record[0]:
                total += record[0]
            else:
                refs += 1
        elif code == vm.SHIFT:
            total += vm.SHIFT_RECORD.unpack(out[i+1:i+17])[0]
            shifts += 1
            i += 17
        else:
            refs += code == vm.REFERENCE
            i += 1
    assert jpegs >= 5 and refs == 1 and jpegs + shifts == len(xs)
    assert total == pytest.approx(-100*vm.WIDTH/960, abs=1.)


def test_live_decoder_hands_each_picture_its_shift_result():
    import struct
    from benibridge import video_measure as vm
    from test_standing_turn import FakeProc, settle
    from test_video_measure import IDR, PPS, SPS, VPS, unit
    procs, yaw = [], look.LookYaw()

    def spawn():
        procs.append(FakeProc(None))
        return procs[-1]
    decoder = vm.LiveDecoder(spawn=spawn, clock=lambda: 0., jpeg=True, on_shift=yaw.add)
    for i in range(2):
        decoder.feed(.1*(i+1), unit(VPS, SPS, PPS, IDR))
    settle(decoder, procs[0], 2)
    jpeg = b"\xff\xd8jpeg"
    nan = float("nan")
    procs[0].answer([vm.PICTURE_SHIFT] + list(vm.SHIFT_RECORD.pack(nan, nan, nan, nan))
                    + list(struct.pack(">I", len(jpeg)) + jpeg))
    decoder.poll()
    assert decoder.newest == (.1, jpeg, (0., True))                 # first picture: no yaw yet
    procs[0].answer([vm.PICTURE_SHIFT] + list(vm.SHIFT_RECORD.pack(-7.448, 0., 0., .9))
                    + list(struct.pack(">I", len(jpeg)) + jpeg))
    decoder.poll()
    arrived, data, (value, held) = decoder.newest
    assert (arrived, data, held) == (.2, jpeg, False) and value == pytest.approx(2.)
    assert decoder.counts["jpegs"] == 2 and decoder.counts["shifts"] == 1
    decoder.close()


# ---- PAN: ch2 as a head angle --------------------------------------------------------------------
def write_cal(folder, **over):
    import json
    import time as _t
    data = dict(behaviour="position", deg_per_count=.2, sign=1, largest_verified_offset=240,
                delay_s=.15, t63_s=.3, time=_t.time(), report="Beni-hold-x.json")
    data.update(over)
    (folder / look.LOOK_CALIBRATION).write_text(json.dumps(data))


def test_calibration_file_chooses_pan_wheels_or_the_default(tmp_path):
    mode, cal, why = look.load_calibration(tmp_path)
    assert mode == "PAN" and cal.deg_per_count == .18 and cal.max_counts == 60 and "Run HOLD" in why
    write_cal(tmp_path)
    mode, cal, why = look.load_calibration(tmp_path)
    assert mode == "PAN" and cal.deg_per_count == .2 and cal.max_counts == 240 and cal.limit_deg == 48
    write_cal(tmp_path, time=0.)
    assert look.load_calibration(tmp_path)[1].max_counts == 240         # never expires
    write_cal(tmp_path, behaviour="rate")
    assert look.load_calibration(tmp_path)[0] == "WHEELS"


def test_look_view_keeps_pan_and_wheels_on_request(tmp_path, runtime):  # noqa: F811
    write_cal(tmp_path, largest_verified_offset=120)            # 24 deg of head pan
    v = look.LookView(tmp_path)
    v.parse("HEADLOOK PAN SLEW=4")
    assert v.mode == "PAN" and v.cal.slew == 4 and "PAN on ch2" in v.settings()
    v.audit(runtime[1])
    offs = {k[1] for k in v.frames if isinstance(k, tuple)}
    assert offs == set(range(-120, 121, 2))
    for k, word in v.frames.items():
        if isinstance(k, tuple):
            hb = runtime[1].RcHeartbeat.unpack(word)
            assert hb.ch0 == 1000 and hb.ch1 == 1000 and hb.ch2 == 1000 + k[1]
    assert isinstance(v.make_trial(.1, 1.).turn, look.PanControl)
    v.parse("HEADLOOK WHEELS")
    assert v.mode == "WHEELS" and v.cal.channel == 1 and v.cal.deg_s_per_count == .12
    assert isinstance(v.make_trial(.1, 1.).turn, look.TurnControl)
    write_cal(tmp_path, behaviour="rate")
    v.parse("HEADLOOK")
    assert v.mode == "COMBO" and v.cal.channel == 1


def test_pan_follows_the_head_within_the_slew_and_clamps_never_stops():
    cal = look.PanCalibration(.2, 1, 100)                 # +-20 deg
    c = look.PanControl(cal)
    t, offs = 0., []
    for i in range(60):
        offs.append(c.step(t, 30., mode="follow"))         # head 30 deg: beyond the range
        t += look.PERIOD
    assert all(abs(b - a) <= 6 for a, b in zip([0] + offs, offs))
    assert offs[-1] == 100 and c.clamped > 0                # clamped at 20 deg, no stop
    assert c.step(t, 30., mode="hold") == 100               # pose gap: hold
    t += look.PERIOD
    assert c.step(t, 30., mode="ramp") == 94                # lost: back towards centre gently
    assert c.step(t + .001, 0., mode="stop") == 0           # a stop: centre at once


def test_pan_dead_band_and_sign():
    c = look.PanControl(look.PanCalibration(.2, -1, 100))
    assert c.step(0., .4, mode="follow") == 0               # inside 0.5 deg: nothing
    assert c.step(.02, 1.2, mode="follow") == -6            # reversed sign
    assert c.step(.04, 1.2, mode="follow") == -6            # 1.2 deg = 6 counts: reached


def test_pan_picture_yaw_reanchors_on_a_break_and_pulls_to_the_model():
    trial = look.LookFollow(lead=0., cal=look.PanCalibration(.2, 1, 100, delay=0., t63=0.))
    trial.phase = "follow"
    trial.turn.log.append((0., 50))                       # 10 deg commanded since t=0
    trial.yaw.value, trial.yaw.breaks = 3., [1.]
    trial._pan_yaw(2.)
    assert trial.yaw.value == pytest.approx(10.) and trial.reanchors == 1
    trial.yaw.value = 4.
    trial._pan_yaw(3.5)                                   # 1.5 s of a 3 s pull: half way
    assert trial.yaw.value == pytest.approx(7.)


def test_pan_has_no_late_rate_stop_after_centring():
    trial = look.LookFollow(lead=0., cal=look.PanCalibration())
    trial.phase, trial.started, trial.began = "follow", 0., 0.
    trial.turn.centred_at = 1.
    trial.yaw.series = [(1.6, 0., 0, 0, 1), (1.8, 2., 0, 0, 1)]
    trial.yaw.last_good = 1.8
    trial._turn_stops(1.81, Rows())
    assert trial.reason is None


def test_a_small_head_pan_is_not_the_look_path(tmp_path):
    write_cal(tmp_path, largest_verified_offset=60, deg_per_count=.12, range_deg=8.4)
    mode, cal, why = look.load_calibration(tmp_path)
    assert mode == "WHEELS" and "8 deg" in why


def write_turn(folder, **over):
    import json
    import time as _t
    from benibridge import standing_turnrate as tr
    data = dict(usable=True, curve=[[80, 5.], [160, 13.], [280, 25.], [400, 37.], [560, 52.]],
                dead_zone_counts=30, sign=1, deg_s_per_count=.095, verified_cap=560, delay_s=.2,
                time=_t.time(), report="Beni-turn1-x.json")
    data.update(over)
    (folder / tr.TURN_CALIBRATION).write_text(json.dumps(data))


def test_wheels_take_turn1s_curve_cap_and_a_03_s_rise(tmp_path, runtime):  # noqa: F811
    write_turn(tmp_path)
    write_cal(tmp_path, range_deg=8.)
    v = look.LookView(tmp_path)
    v.parse("HEADLOOK")
    assert v.mode == "COMBO" and v.cal.max_counts == 560 and v.cal.curve
    assert v.cal.slew_counts == 38                       # 560 counts in 15 heartbeats
    assert v.rate_max == 52. and "560 counts" in v.why
    assert v.cal.counts(25.) == 280 and v.cal.counts(90.) == 560 and v.cal.rate(160) == 13.
    v.audit(runtime[1])
    assert max(k[1][0] for k in v.frames if isinstance(k, tuple)) == 560        # COMBO: (ch1, ch2)
    assert v.frames.get((0, (570, 0))) is None


def test_feed_forward_turns_with_the_head_before_the_error_grows():
    cal = look.Calibration(slew_counts=200)
    c = look.TurnControl(cal)
    c.estimate = lambda yaw, now: yaw.value
    yaw = Pictures()
    offs = []
    for i in range(12):                                  # head turning at 20 deg/s
        t = i*.02
        yaw.last_good = t
        yaw.value = 20*t - 3.5                           # Beni 3.5 deg behind
        offs.append(c.step(t, 20*t, yaw, True))
    # error 3.5 alone asks 14 deg/s (160 counts); with the head's 20 deg/s it is capped at 30
    assert c.ff == pytest.approx(20., abs=.5) and offs[-1] == 160
    yaw.value = 20*.24 - 1.                              # error 1, but the head still turning
    assert c.step(.24, 20*.24, yaw, True) != 0 and c.turning
