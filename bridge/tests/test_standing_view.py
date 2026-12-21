"""Headset view: pictures added to the follow without changing it. Fake link, camera and headset."""
import hmac
import json
import os
import struct
import time
import uuid

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import pan_trial, standing_follow as follow, standing_nod as nod
from benibridge import standing_view as view, video_measure as vm
from benibridge.feedback import MODE, POWER, ROBOT
from test_standing_follow import KEY, FakeHeadset, ramp, sign
from test_standing_nod import BODY, MANUAL, POWER_INFO, encode, runtime  # noqa: F401


@pytest.mark.parametrize("text,want", [
    ("HEADVIEW", (False, follow.LEAD, follow.GAIN, view.VIDEO_LAG, view.FOCAL)),
    ("headview long", (True, follow.LEAD, follow.GAIN, view.VIDEO_LAG, view.FOCAL)),
    ("HEADVIEW 0.1 0.8", (False, .1, .8, view.VIDEO_LAG, view.FOCAL)),
    ("HEADVIEW LONG 0 1 0.3 220", (True, 0., 1., .3, 220.)),
])
def test_prompt(text, want):
    assert view.parse(text) == want


@pytest.mark.parametrize("text", ["", "HEADNOD", "HEADVIEW 0.1 1 0.7", "HEADVIEW 0.1 1 0.2 100",
                                  "HEADVIEW 0.4", "HEADVIEW 1 1 1 1 1", "HEADVIEW x"])
def test_prompt_refuses(text):
    with pytest.raises(view.Stop):
        view.parse(text)


class Rows:
    def __init__(self):
        self.rows = []

    def add(self, t, phase, pitch_tenths):
        self.rows.append((t, phase, 4, 3, 0, pitch_tenths, 0, 0, 111, 0., 0.))


def test_camera_pitch_is_status_pitch_at_arrival_minus_lag_relative_to_centre_level():
    w = Rows()
    for i in range(30):                          # centre at -1.0 deg (tenths -10)
        w.add(i*.1, "center", -10)
    for i in range(30, 60):                      # follow: pitch falls 1 deg per 0.1 s (camera up)
        w.add(i*.1, "follow", -10 - (i-29)*10)
    p = view.Pitch(w)
    p.update()
    assert p.level == -1.0
    # Arrival 4.25 s, lag 0.21: capture 4.04 s, between rows 4.0 (-12°) and 4.1 (-13°): -12.4°.
    assert p.camera_up(4.25, .21) == round(11.4*100)
    assert p.camera_up(100., .21) == round((31.0-1.0)*100)      # held at the last row
    assert view.Pitch(Rows()).camera_up(1., .2) == 0             # no history: level


class Sock:
    def __init__(self, busy_after=None):
        self.sent, self.busy_after = [], busy_after

    def sendto(self, data, peer):
        if self.busy_after is not None and len(self.sent) >= self.busy_after:
            raise BlockingIOError
        self.sent.append((data, peer))


class Handset:
    def __init__(self):
        self.key, self.sid, self.peer = KEY, str(uuid.uuid4()), ("192.168.7.40", 5000)

    def sign(self, body):
        return body + hmac.digest(self.key, body, "sha256")


def check(handset, packet):
    body, tag = packet[:-32], packet[-32:]
    assert hmac.compare_digest(tag, hmac.digest(KEY, handset.sid.encode() + body, "sha256"))
    return body


def test_sender_sends_a_tag_then_bpv1_fragments():
    hs, sock = Handset(), Sock()
    sender = view.Sender(hs, 213.4)
    jpeg = bytes(range(256))*10                  # 2560 bytes: 3 fragments
    assert sender.send(sock, jpeg, 1.0, -345, 1.02)
    packets = [check(hs, p) for p, _ in sock.sent]
    assert [p[:4] for p in packets] == [b"bpt1", b"bpv1", b"bpv1", b"bpv1"]
    magic, number, up, ms, focal, flags = view.TAG.unpack(packets[0])
    assert (number, up, ms, focal, flags) == (1, -345, 1020, 2134, 0)
    parts = [view.FRAGMENT.unpack(p[:12]) for p in packets[1:]]
    assert parts == [(b"bpv1", 1, i, 3) for i in range(3)]
    assert b"".join(p[12:] for p in packets[1:]) == jpeg
    assert max(len(p) + 32 for p in packets) <= 1144   # the headset's packet limit
    assert sender.ages == [20.0] and sender.tags == [-345]


def test_sender_drops_on_a_busy_socket_and_oversize_pictures():
    hs = Handset()
    sender = view.Sender(hs, 213.4)
    assert not sender.send(Sock(busy_after=2), b"x"*3000, 1., 0, 1.)
    assert not sender.send(Sock(), b"x"*(48*1100+1), 1., 0, 1.)
    assert sender.counts == dict(pictures=0, notices=0, dropped_busy=1, dropped_size=1)
    sock = Sock()
    sender.notice(sock, 2.)
    body = check(hs, sock.sent[0][0])
    assert view.TAG.unpack(body)[5] == view.FLAG_NO_PICTURE


class FakeVideo:
    """Pictures on demand; can fail or stall."""

    def __init__(self, every=.033, fail_at=None, stall_at=None):
        self.every, self.fail_at, self.stall_at = every, fail_at, stall_at
        self.arrivals, self.failed, self.decoder = [], None, None
        self.next = 0.
        self.now = 0.
        self.stalled = False

    def start(self):
        pass

    def segment(self, data, more, arrived):
        pass

    def newest(self):
        now = self.now
        if self.failed:
            return None
        if self.fail_at is not None and now >= self.fail_at:
            raise RuntimeError("decoder broke")
        if self.stall_at is not None and now >= self.stall_at and not self.stalled:
            self.stalled = True
            time.sleep(.06)                      # real time: the loop gap is measured by the clock
        if self.every and now >= self.next:
            self.next = now + self.every
            self.arrivals.append(now - .01)
            return now - .01, b"\xff\xd8" + b"j"*3000
        return None

    def fail(self, exc):
        self.failed = str(exc)

    def close(self):
        pass


def drive(runtime, monkeypatch, video=None, seconds=30., silent_video_after=None):  # noqa: F811
    """The follow test's fake Beni and headset; returns heartbeat values, runner and sockets."""
    clock = [0.]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    monkeypatch.setattr("time.sleep", lambda _: None) if video is None or video.stall_at is None \
        else None
    transport, media = runtime
    to_app, to_device, frames = [], [], []
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    watch, trial = nod.Watch(), follow.Follow(6.)
    holder = {}

    def make_link():
        holder["link"] = nod.StandingLink(to_device.append,
                                          (private, pair_id, dev.public_key().public_bytes_raw()),
                                          watch, transport, media, steps=follow.FOLLOW_STEPS)
        return holder["link"]

    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)
    device.ucp.on_hb = lambda raw: frames.append((clock[0], raw)) if len(raw) == 8 else None
    headset = FakeHeadset(ramp([(0, 0), (6.5, 0), (7, 80), (9, -80), (60, -80)]))
    handset = pan_trial.Headset(KEY, nod=True)
    sock = Sock()
    if video is None:
        runner = follow.Runner(handset, trial, watch, make_link)
    else:
        runner = view.ViewRunner(handset, trial, watch, sock, make_link, video, .21, 213.4)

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
        if video is not None:
            video.now = now
            if silent_video_after is not None and now >= silent_video_after:
                video.every = 0
        if "link" in holder and i % 20 == 0:
            allowed = {raw: k for k, raw in holder["link"].frames.items()}
            late = [allowed[raw] for t, raw in frames if now-t >= .1]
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
    link = holder["link"]
    allowed = {raw: k for k, raw in link.frames.items()}
    return [(round(t, 3), allowed[raw]) for t, raw in frames], runner, sock, trial, handset


@pytest.mark.parametrize("make", [lambda: FakeVideo(), lambda: FakeVideo(fail_at=8.),
                                  lambda: FakeVideo(every=0)])
def test_follow_is_identical_with_pictures_without_them_and_when_the_decoder_fails(
        runtime, monkeypatch, make):  # noqa: F811
    plain, _, _, plain_trial, _ = drive(runtime, monkeypatch)
    beats, runner, sock, trial, handset = drive(runtime, monkeypatch, make())
    assert beats == plain and trial.events == plain_trial.events and trial.complete
    tags = [check(handset, p) for p, _ in sock.sent if p[:4] == b"bpt1"]
    if runner.video.fail_at is not None:
        assert runner.errors and "decoder broke" in runner.errors[0][1]
        assert runner.video.failed
    if runner.video.every and runner.video.fail_at is None:
        sent = [view.TAG.unpack(t) for t in tags if view.TAG.unpack(t)[5] == 0]
        assert sent and all(-3000 < s[2] < 3000 for s in sent)
        assert any(s[2] < -200 for s in sent) and any(s[2] > 200 for s in sent)  # head up and down
    assert all(p[:4] in (b"bpt1", b"bpv1") for p, _ in sock.sent)


def test_a_stalled_decoder_poll_is_reported_and_the_follow_carries_on(runtime, monkeypatch):  # noqa: F811
    beats, runner, sock, trial, handset = drive(runtime, monkeypatch, FakeVideo(stall_at=8.))
    assert trial.complete
    # The synthetic clock does not move during the stall, so the gap is in the video work time.
    assert max(runner.work) >= .05


def test_no_picture_for_one_second_sends_a_notice_and_the_follow_carries_on(runtime, monkeypatch):  # noqa: F811
    beats, runner, sock, trial, handset = drive(runtime, monkeypatch, FakeVideo(), silent_video_after=8.)
    notices = [(view.TAG.unpack(check(handset, p))) for p, _ in sock.sent
               if p[:4] == b"bpt1" and view.TAG.unpack(check(handset, p))[5] == view.FLAG_NO_PICTURE]
    assert trial.complete and notices
    first_ms = notices[0][3]
    assert 8950 <= first_ms <= 9050
    gaps = [b[3]-a[3] for a, b in zip(notices, notices[1:])]
    assert all(495 <= g <= 510 for g in gaps)


def test_headset_feedback_is_read_and_never_reaches_the_pose_reader():
    trial = follow.Follow()
    hs = pan_trial.Headset(KEY, nod=True)
    runner = view.ViewRunner(hs, trial, nod.Watch(), Sock(), lambda: None, FakeVideo(every=0), .21, 213.4)
    sid = str(uuid.uuid4())
    peer = ("192.168.7.40", 5000)
    runner.head(sign(f"pan1 {sid} hello".encode()), peer, 0.)
    runner.head(sign(f"pan1 {sid} nview 120 133".encode()), peer, 1.)
    runner.head(sign(f"pan1 {sid} nview x 1".encode()), peer, 1.1)
    runner.head(sign(f"pan1 other nview 5 5".encode()), peer, 1.2)
    runner.head(b"pan1 " + sid.encode() + b" nview 1 1" + b"\0"*32, peer, 1.3)  # bad tag: to Headset
    assert runner.feedback == [[1., 120, 133]] and trial.reason is None


def test_video_joins_segments_feeds_the_decoder_and_keeps_only_the_newest():
    class Dec:
        def __init__(self):
            self.fed, self.newest, self.counts, self.events, self.decoded_at = [], None, {}, [], []

        def feed(self, arrived, unit):
            self.fed.append((arrived, unit))

        def poll(self):
            pass

        def close(self):
            pass
    v = view.Video(Dec)
    v.start()
    v.segment(b"ab", True, 1.)
    v.segment(b"cd", False, 1.01)
    assert v.decoder.fed == [(1.01, b"abcd")] and v.arrivals == [1.01]
    v.decoder.newest = (1.01, b"jpeg")
    assert v.newest() == (1.01, b"jpeg") and v.newest() is None

    def broken():
        raise OSError("no worker")
    w = view.Video(broken)
    w.start()
    assert w.failed.startswith("OSError") and w.newest() is None
    w.segment(b"x", False, 1.)                   # still counts pictures
    assert w.arrivals == [1.]


class Proc:
    def __init__(self):
        r, w = os.pipe()
        self.r, self.w = r, w
        self.stdout = os.fdopen(r, "rb", buffering=0)
        self.stdin = self
        self.returncode = None

    def write(self, data):
        pass

    def flush(self):
        pass

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = -15

    def wait(self, timeout=None):
        return 0


def test_live_decoder_reads_pictures_split_across_reads_and_keeps_the_newest():
    procs = []

    def spawn():
        procs.append(Proc())
        return procs[-1]
    d = vm.LiveDecoder(spawn=spawn, clock=lambda: 0., jpeg=True)
    key = b"\x00\x00\x00\x01" + bytes([19 << 1, 1, 0xBB])
    for i in range(3):
        d.feed(float(i), key)
    reply = (bytes([vm.PICTURE]) + struct.pack(">I", 4) + b"AAAA" + bytes([vm.DECODED])
             + bytes([vm.PICTURE]) + struct.pack(">I", 3) + b"BBB")
    os.write(procs[0].w, reply[:7])
    d.poll()
    assert d.newest is None and d.counts["jpegs"] == 0
    os.write(procs[0].w, reply[7:])
    d.poll()
    assert d.newest == (2., b"BBB") and d.counts["jpegs"] == 2 and d.counts["jpegs_replaced"] == 1
    assert d.counts["decoded"] == 3 and not d.pending
    d.close()


def test_worker_makes_colour_jpegs_no_faster_than_30_a_second_and_only_when_idle():
    pytest.importorskip("PIL")
    import io
    from test_video_measure import hevc_units
    units = hevc_units([0]*40)
    src = io.BytesIO(b"".join(struct.pack(">I", len(u)) + u for u in units))
    out = io.BytesIO()
    t = [0.]

    def clock():
        t[0] += 1/120                           # two reads per call pair: 60 units a second
        return t[0]
    vm._worker(src, out, jpeg=True, clock=clock)
    data, codes, pictures = out.getvalue(), [], []
    i = 0
    while i < len(data):
        code = data[i]
        codes.append(code)
        if code == vm.PICTURE:
            n, = struct.unpack(">I", data[i+1:i+5])
            pictures.append(data[i+5:i+5+n])
            i += 5 + n
        else:
            i += 1
    assert len(codes) == len(units)
    assert 5 <= len(pictures) <= len(units)//2 and all(p[:2] == b"\xff\xd8" for p in pictures)
    from PIL import Image
    image = Image.open(io.BytesIO(pictures[0]))
    assert image.size == (384, 288) and image.mode == "RGB"
    # Input always waiting: a JPEG only every second period, so output never queues behind input.
    t[0] = 0.
    busy = io.BytesIO()
    vm._worker(io.BytesIO(src.getvalue()), busy, jpeg=True, waiting=lambda: True, clock=clock)
    assert 0 < busy.getvalue().count(b"\xff\xd8\xff") < len(pictures)


def test_report_has_the_view_fields():
    v = view.View.__new__(view.View)
    v.lag, v.focal, v.gc_pauses = .21, 213.4, [[1., 2, 7.5]]

    class R:
        pass
    r = R()
    r.sender = view.Sender(Handset(), 213.4)
    r.sender.sent_at, r.sender.bytes, r.sender.ages, r.sender.tags = [1., 1.1], [9000, 9100], [20., 30.], [-100, 250]
    r.video = FakeVideo()
    r.video.arrivals = [.95, 1.05]
    r.started, r.errors, r.stalls, r.work, r.feedback = .9, [], [[1.5, 61.2, "follow"]], [.001, .002], \
        [[1., 10, 12], [2., 40, 44]]

    class P:
        level = -1.0
    r.pitch = P()

    class T:
        began = .5
    out = v.report(r, None, T())["view"]
    json.dumps(out, allow_nan=False)
    assert out["tag_camera_up_hundredths"] == dict(min=-100, max=250)
    assert out["loop_gaps_over_40ms"] == [[1000, 61.2, "follow"]] and out["gc_pauses"] == [[500, 2, 7.5]]
    assert out["headset"]["shown_per_s"] == 30.0 and out["headset"]["newest_shown"] == 44


def test_beni_fpv_feedback_carries_arrivals_challenges_tick_gaps_and_the_join_path():
    trial = follow.Follow()
    hs = pan_trial.Headset(KEY, nod=True)
    runner = view.ViewRunner(hs, trial, nod.Watch(), Sock(), lambda: None, FakeVideo(every=0), .21, 213.4)
    sid = str(uuid.uuid4())
    peer = ("192.168.7.40", 5000)
    runner.head(sign(f"pan1 {sid} hello".encode()), peer, 0.)
    runner.head(sign(f"pan1 {sid} nview 120 133 140 900 35 last".encode()), peer, 1.)
    runner.head(sign(f"pan1 {sid} nview 130 143 150 950 240 found".encode()), peer, 2.)
    runner.head(sign(f"pan1 {sid} nview 1 2 3 4 5 BAD!".encode()), peer, 2.5)   # path not a word
    assert runner.feedback[:2] == [[1., 120, 133, 140, 900, 35, "last"],
                                   [2., 130, 143, 150, 950, 240, "found"]]
    assert runner.feedback[2] == [2.5, 1, 2]
    out = view.View._headset(None, runner, lambda t: round(t*1000))
    assert out["joined_via"] == "found" and out["longest_tick_gap_ms"] == 240
    assert out["received_per_s"] == 10.0 and out["tick_gaps_over_100_ms"] == [[2000, 240]]
