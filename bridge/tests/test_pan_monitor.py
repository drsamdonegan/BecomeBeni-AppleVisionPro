"""Camera traffic and freshness gates with in-memory sockets."""
import hmac
import struct
from types import SimpleNamespace
import pytest

pytest.importorskip("nebi")

from benibridge.pan_monitor import Monitor
from benibridge.pan_trial import Headset, Stop
from benibridge.pan_smooth import SmoothGuard, SmoothTrial
from test_pan_tracking import Bench
from test_pan_smooth import turn

SID = "12345678-1234-4567-abcd-1234567890ab"
PEER = ("192.168.7.2", 3456)
KEY = b"012345678912"


def session():
    monitor = Monitor()
    headset = Headset(KEY, tracking=True, smooth=True, monitor=monitor)
    headset.read(headset.sign(f"pan1 {SID} hello".encode()), PEER, 0)
    return monitor, headset


def pose(link, answer, t):
    msg = link.ask("liveCheck", t)[:-32].split(b" ")
    data = link.sign(b" ".join([*msg[:2], b"pose", *msg[3:5], answer.encode()]))
    return link.read(data, PEER, t+.01)


def test_one_peer_jpeg_fragment_auth_and_receipt_lifetime():
    out = []
    head = SimpleNamespace(sendto=lambda data, peer: out.append((data, peer)))
    m, link = session()
    assert pose(link, "vwait:0", .1) == (.1, None)
    jpeg = b"x"*2480
    for t in [.2, .25, .3]:
        assert not m.fresh(t)
        m.send(head, link, t, jpeg, t+.015)
        assert pose(link, f"v-82:{m.number}", t+.02) == (t+.02, -82)
    assert m.fresh(.4)
    for i, (data, peer) in enumerate(out):
        assert peer == PEER
        assert struct.unpack(">4sIHH", data[:12]) == (b"bpv1", 1+i//3, i%3, 3)
        assert data[12:-32] == jpeg[(i%3)*1100:(i%3+1)*1100]
        assert data[-32:] == hmac.digest(KEY, SID.encode()+data[:-32], "sha256")
    assert len(out) == 9
    assert pose(link, "v-82:3", .57) == (.57, -82)
    assert not m.fresh(.601)
    assert m.summary()["receipts"] == 3
    with pytest.raises(Stop):
        pose(link, "v0:2", .7)


@pytest.mark.parametrize("answer", ["v0", "v0:", "v0:99", "v0:-1", "t0", "s0", "0"])
def test_no_fabricated_receipts_or_mode_change(answer):
    _, link = session()
    with pytest.raises(Stop):
        pose(link, answer, .1)


def test_discard_expired_video_and_no_receipts_for_partial_writes():
    def blocked(*args):
        raise BlockingIOError
    m, link = session()
    head = SimpleNamespace(sendto=blocked)
    m.send(head, link, .1, b"expired", .24)
    m.send(head, link, .2, b"blocked", .25)
    m.receipt(1, .26)
    assert not m.fresh(.26)
    assert not m.delays
    assert m.skipped == 2


def test_live_trial_needs_real_advancement_and_disarms_on_stale_monitor():
    m, link = session()
    b = Bench()
    b.trial = SmoothTrial(live=True)
    b.guard = SmoothGuard(m)
    assert b.trial.prompt(0) == "liveWait"
    b.run(2.5, turn=lambda _: 0)
    assert b.trial.prompt(2.5) == "liveCheck" and not b.output
    head = SimpleNamespace(sendto=lambda *args: None)
    for i in range(25, 50):
        t = i/10
        m.send(head, link, t-.015, b"frame", t)
        m.receipt(m.number, t)
        b.run(t+.1, turn=lambda t: turn(t-1), gain=7/6, lag=.055)
    assert b.guard.started and b.trial.sides
    with pytest.raises(Stop, match="camera view"):
        b.run(6, turn=lambda t: turn(t-1), gain=7/6, lag=.055)
    assert b.output[-1][0] <= 5.185


def test_smooth_rejects_track_or_camera_reply():
    for wrong in ("v0:0", "t0", "0"):
        h = Headset(KEY, tracking=True, smooth=True)
        h.read(h.sign(f"pan1 {SID} hello".encode()), PEER, 0)
        assert pose(h, "swait", .1) == (.1, None)
        with pytest.raises(Stop):
            pose(h, wrong, .2)


def test_live_requires_camera_gate():
    trial = SmoothTrial(live=True)
    with pytest.raises(Stop, match="configuration"):
        trial.tick(0, SmoothGuard())
