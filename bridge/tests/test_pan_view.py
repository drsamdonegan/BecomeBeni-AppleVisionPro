"""Signed in-memory headset and owner preview. No motor transport or real devices."""
import hmac
import json
import struct

import pytest

from benibridge import check_pan_link as link, check_pan_view as view
from test_folded_pan import KEY, PEER, SID, packet
from test_pan_load import LoadRun
from test_pan_both import Both


class Video:
    def __init__(self, media):
        self.latest = None
        self.closed = False

    def receive(self, stream, data, flags, *, arrived):
        assert stream == 1 and not self.closed and arrived is not None
        self.latest = arrived, b"PRIVATE_JPEG"*120

    def poll(self):
        frame, self.latest = self.latest, None
        return frame

    def summary(self):
        return {}

    def close(self):
        self.closed = True


class Panel(LoadRun):
    def __init__(self):
        super().__init__()
        self.check = view.ViewCheck()
        self.head = self.check.make_peer(KEY)
        self.status = view.ViewStatus(self.robot, self.status.identity, self)
        self.number = self.challenges = 0
        self.phases = set()

    def select(self, *args):
        ready = Both.select(self, *args)
        if self.streaming and self.now-self.last_frame >= .054 and self.scenario != "missing":
            self.last_frame = self.status.received = self.now
            self.status.viewer.core.ucp.on_media(1, b"\0\0\1\x26\1\x80PRIVATE_PICTURE", 0)
        return ready

    def check_topics(self, ucp):
        assert self.topics == [self.core.TOPIC_SEC_APP]*2
        assert not self.streaming and ucp.hb_payload is None
        assert all(t >= 0 and topic in ("app/cmd/vt/status_req", "app/cmd/vt/set_mode_req",
                                       "app/cmd/vt/req_iframe") for topic, mode, t in self.requests)

    def sendto(self, data, peer):
        assert peer == PEER
        if data.startswith(b"bpv1"):
            assert self.check.start and self.status.viewer.was_ready
            assert hmac.compare_digest(hmac.digest(KEY, SID.encode()+data[:-32], "sha256"), data[-32:])
            number, index, count = struct.unpack(">IHH", data[4:12])
            if index+1 == count:
                self.number = number
            return
        _, _, _, index, token, phase = data[:-32].decode().split()
        self.phases.add(phase)
        mode = self.check.mode
        if phase in (mode+"Done", "halt"):
            self.endpoint = phase
            return
        assert phase.startswith(mode)
        self.challenges += 1
        if self.scenario == "cancel" or self.scenario == "stop" and self.now >= 54:
            self.pending.append(packet("stop"))
            return
        if self.scenario == "lost" and self.now >= 50.6:
            return
        if self.challenges < 12:
            assert not self.sent and not self.number and phase == mode+"Wait"
            value = self.head.prefix+"wait:0"
        elif self.scenario == "wrong":
            value = "p0"
        else:
            frame = self.number
            if self.scenario == "freeze":
                frame = min(frame, 5)
            if self.scenario == "unseen":
                frame = 0
            value = f"{self.head.prefix}60:{frame}"
        self.pending.append(packet(f"pose {index} {token} {value}"))

    def exercise(self, monkeypatch, scenario):
        monkeypatch.setattr(view, "PanVideo", Video)
        try:
            with self.check.prepare(self.status):
                self.run(monkeypatch, scenario)
        finally:
            assert self.status.video.closed
            self.check.finish(self.head, self.report)
            assert self.report["rc_hb_tx"] == 0
            assert "PRIVATE" not in json.dumps(self.report)


def test_video_only(monkeypatch):
    t = Panel()
    t.exercise(monkeypatch, "ack")
    panel = t.report["panel"]
    assert t.report["complete"] and t.endpoint == "liveDone"
    assert {"liveWait", "liveCheck", "live15", "live1", "liveDone"} <= t.phases
    assert panel["receipts"] > 200 and panel["countdown_started"]
    assert 15000 <= panel["observed_ms"] < 15020
    assert [mode for _,mode,_ in t.requests if mode is not None] == [1, 0]


@pytest.mark.parametrize("scenario, message", [
    ("cancel", "Stopped by headset"), ("wrong", "Wrong Beni Pan mode"),
    ("stop", "Stopped by headset"), ("lost", "Headset link interrupted"),
    ("freeze", "receipt expired"), ("unseen", "Timed out waiting"),
    ("missing", "Timed out waiting|No video bytes")])
def test_shutdown(monkeypatch, scenario, message):
    t = Panel()
    with pytest.raises(view.Stop, match=message):
        t.exercise(monkeypatch, scenario)
    assert t.endpoint == "halt" and not t.report["complete"]
    if scenario in ("cancel", "wrong"):
        assert not t.sent and not t.number and not t.report["robot_session"]
    elif scenario == "lost":
        assert [topic for topic, _, _ in t.requests] == ["app/cmd/vt/status_req"]
        assert not t.number
    else:
        assert t.requests[-1][1] == 0


@pytest.mark.parametrize("word", ["LIVE", "LOAD", "TRACK", ""])
def test_requires_view(monkeypatch, tmp_path, word):
    monkeypatch.setattr(link, "load_key", lambda: b"k"*32)
    monkeypatch.setattr("builtins.input", lambda _: word)
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: pytest.fail("network access"))
    link.main(tmp_path, status_factory=view.camera_view, probe=view.ViewCheck())
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("message,saved", [
    ("Monitor decoder backlog", "Monitor decoder backlog"),
    ("PRIVATE_JPEG", "Monitor input failed"),
])
def test_viewer_exposes_only_known_receiver_errors(monkeypatch, message, saved):
    from types import SimpleNamespace
    ucp = SimpleNamespace(connected=True)
    viewer = SimpleNamespace(core=SimpleNamespace(state="ready", ucp=ucp),
                             receive=lambda *args: None)
    monkeypatch.setattr(view.CameraStatus, "make_viewer", lambda self: viewer)
    status = object.__new__(view.ViewStatus)
    status.received = 0
    def fail(*args, **kwargs):
        raise RuntimeError(message)
    status.video = SimpleNamespace(receive=fail)
    status.make_viewer()
    with pytest.raises(RuntimeError):
        ucp.on_media(1, b"PRIVATE_JPEG", 0)
    assert status.receiver_error == saved
