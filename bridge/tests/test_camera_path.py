"""No local network, headset, device or pairing file required."""
from contextlib import nullcontext
import json
import socket

import pytest
from test_pan_load import LoadRun
from test_pan_both import Both
from benibridge import check_camera_path as path
from benibridge.camera_stats import CameraStats, PERF


class PreviewRun(LoadRun):
    def __init__(self, scenario):
        super().__init__()
        self.scenario = scenario
        self.pending.clear()
        self.check.start = self.now-10

    def poll(self, *args):
        ready = Both.select(self, [self.robot])
        if self.streaming and self.scenario != "missing" and self.now-self.last_frame > .04:
            self.last_frame = self.now
            # Deliver an actual channel-1 datagram through the packet parser.
            ucp = self.device.ucp
            self.incoming.append(self.core.ucp_segment(b"\0\0\1\x26\1\x80PRIVATE_FRAME",
                flags=5, sn=ucp.snd_nxt, una=ucp.rcv_nxt))
            ucp.snd_nxt = (ucp.snd_nxt + 1) & 0xffff
        return ready

    def recv(self, size):
        self.poll()
        if not self.incoming:
            raise socket.timeout()
        return self.incoming.pop(0)


@pytest.mark.parametrize("scenario", ["ack", "missing"])
@pytest.mark.parametrize("receiver", ["standalone", "pan"])
def test_preview_datagrams(monkeypatch, receiver, scenario):
    t = PreviewRun(scenario)
    row = {}
    monkeypatch.setattr(path.time, "monotonic", lambda: t.now)
    monkeypatch.setattr(path.select, "select", t.poll)
    if receiver == "standalone":
        original = path.paired.Viewer
        def make(*args, **kwargs):
            t.status.viewer = original(*args, **kwargs)
            return t.status.viewer
        t.robot.connect = t.robot.settimeout = lambda *_: None
        t.robot.recv = t.recv
        monkeypatch.setattr(path.paired, "Viewer", make)
        monkeypatch.setattr(path.paired, "load_pair", lambda *_: t.status.identity)
        monkeypatch.setattr(path.paired.socket, "socket", lambda *_: nullcontext(t.robot))
        path.standalone("192.168.7.1", "192.168.7.19", row)
    else:
        monkeypatch.setattr(path, "camera_link", lambda *_: nullcontext(t.status))
        if scenario == "missing":
            with pytest.raises(path.Stop, match="No video bytes"):
                path.pan_receiver("192.168.7.1", "192.168.7.19", row)
        else:
            path.pan_receiver("192.168.7.1", "192.168.7.19", row)
    while t.outgoing:
        t.device.on_dgram(t.outgoing.pop(0))
    t.check_topics(t.status.viewer.core.ucp)
    assert not row["status_missing"] and row["rc_hb_tx"] == 0
    assert "PRIVATE" not in json.dumps(row) and t.core.UCP_LEAVE in t.sent
    if scenario == "ack":
        assert row["outcome"] == "Sustained pictures"
        assert row["pictures"] == row["video_headers"] == row["video_segments"] > 145
    else:
        assert row["outcome"] == "No video channel packets" and row["key_requests"] == 3


def test_metadata_allowlist():
    stats = CameraStats()
    msg = stats.types[PERF]()
    msg.data.fps = 0
    msg.data.tx_bitrate = 1234
    stats.observe(PERF, msg.SerializeToString(), 1.)
    stats.observe(PERF, b"\xff", 1.1)
    stats.observe("PRIVATE", b"SECRET", 1.2)
    assert stats.ranges == {"fps": (0, 0), "tx_bitrate": (1234, 1234)}
    assert stats.counts == {"performance": 2, "performance_unreadable": 1}


@pytest.mark.parametrize("case", ["cancel", "network", "interrupt", "fault", "both"])
def test_launcher(monkeypatch, tmp_path, case):
    calls = []
    def fake(address, source, row):
        calls.append(row["name"])
        row.update(authenticated=True, status_missing=[], fault=case == "fault",
                   rc_hb_tx=0, outcome="Sustained pictures")
        if case == "interrupt":
            raise KeyboardInterrupt
    monkeypatch.setattr("builtins.input", lambda *_: "LOAD" if case == "cancel" else "PATH")
    monkeypatch.setattr(path.pilot, "hotspot_address", lambda: "192.168.7.1")
    monkeypatch.setattr(path.pilot, "route_source", lambda *_: "changed" if case == "network" and calls else "private")
    monkeypatch.setattr(path, "standalone", fake)
    monkeypatch.setattr(path, "pan_receiver", fake)
    monkeypatch.setattr(path.time, "sleep", lambda *_: None)
    assert path.run(tmp_path) == int(case != "both")
    if case == "cancel":
        assert not calls and not list(tmp_path.iterdir())
        return
    assert len(calls) == (2 if case == "both" else 1)
    report, = tmp_path.iterdir()
    assert report.stat().st_mode & 0o777 == 0o600 and "private" not in report.read_text()
    assert not json.loads(report.read_text())["motion_authorized"]


def test_preview_changes_keep_order_including_zero_configuration():
    from benibridge.camera_stats import CAMERA
    stats = CameraStats()
    for t, width, height, fps in [(0,1920,1440,60), (.2,1920,1440,60),
                                  (1.3,0,0,0), (2.5,1920,1440,60)]:
        message = stats.types[CAMERA]()
        message.data.vt_width, message.data.vt_height, message.data.vt_frame_rate = width, height, fps
        stats.observe(CAMERA, message.SerializeToString(), t)
    assert stats.preview_changes == [[0,1920,1440,60], [1300,0,0,0], [2500,1920,1440,60]]
