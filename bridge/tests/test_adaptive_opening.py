"""Run the Adaptive launcher end to end with both endpoints in memory."""
from contextlib import contextmanager, nullcontext
import json
import shutil
import struct
import sys

import pytest

from test_camera_handoff import Camera, X25519PrivateKey
from test_folded_pan import KEY, PEER, SID, packet
from test_pan_view import Video
from benibridge import check_adaptive as adaptive, check_pan_link as link, check_pan_view as view
from benibridge import paired_runtime


@pytest.fixture(scope="module")
def library():
    if not shutil.which("swiftc") or not paired_runtime.ROOT.exists():
        pytest.skip("Swift or pinned transport unavailable")
    return adaptive.build_library()


class Rig:
    def __init__(self, probe, cases, scenario):
        self.probe, self.cases, self.scenario = probe, cases, scenario
        self.calls = []
        self.now = 50.
        self.frame = self.asks = 0
        self.pending = [packet("hello")]  # must be discarded before code
        self.connected = False

    @contextmanager
    def open(self, source):
        if self.calls:
            assert self.calls[-1].closed and self.calls[-1].left
            assert self.probe.shown is None and not self.asks
        core, _ = paired_runtime.load()
        key = X25519PrivateKey.generate()
        identity = X25519PrivateKey.generate(), b"t"*16, key.public_key().public_bytes_raw()
        cam = Camera(core, identity, key, self, self.cases[len(self.calls)])
        if cam.case == "automatic":
            # Simulate an already active stream without a set_mode handshake.
            cam.case, cam.streaming = "ack", True
        self.calls.append(cam)
        try:
            yield view.ViewStatus(cam, identity, self)
        finally:
            cam.closed = True

    def select(self, readers, *_):
        if readers == [sys.stdin]:
            return [], [], []
        assert self.now < 150
        cam = self.calls[-1]
        ready = []
        if self.scenario == "slow owner" and self.now == 50.:
            self.now += 7.1
        try:
            self.incoming = cam.recv(65536)
            ready.append(cam)
        except TimeoutError:
            pass
        if self.scenario == "cancel" and self.now > 50.6:
            ready.append(sys.stdin)
        shown = self.probe.shown
        if shown is not None and not self.connected:
            assert self.probe.frames >= 3 and self.probe.status.viewer.was_ready
            assert self.probe.monitor.number == 0 and self.probe.head.peer is None
            if self.scenario == "stall":
                cam.case = "missing"
            elif self.scenario != "abandoned" and self.now-shown > .5:
                self.connected = True
                self.pending.append(packet("hello"))
        if self.pending:
            ready.append(self)
        return ready, [], []

    def receive(self, cam):
        return self.incoming, None, round(self.now*1e9)

    def bind(self, address):
        self.address = address

    def setblocking(self, value):
        assert not value

    def getsockname(self):
        return self.address

    def recvfrom(self, size):
        return self.pending.pop(0), PEER

    def sendto(self, data, peer):
        assert self.connected and peer == PEER
        if data.startswith(b"bpv1"):
            assert self.probe.start is not None
            assert self.probe.monitor.last_source > self.probe.monitor.setup_after
            self.frame, = struct.unpack(">I", data[4:8])
            return
        _, _, _, index, token, phase = data[:-32].decode().split()
        if phase in ("halt", self.probe.done_prompt):
            return
        self.asks += 1
        if self.scenario == "stop" and self.frame > 5:
            self.pending.append(packet("stop"))
            return
        if self.asks < 10:
            assert not self.frame and phase == self.probe.mode + "Wait"
            value = "wait"
        else:
            t = self.now - (self.probe.countdown or self.now)
            value = "60" if 1 < t < 4 else "-60" if 7 < t < 10 else "0"
        self.pending.append(packet(f"pose {index} {token} {self.probe.head.prefix}{value}:{self.frame}"))


@pytest.mark.parametrize("cases,scenario,code,passed", [
    (["ack"], "success", True, True),
    (["ack"], "slow owner", True, False),
    (["timeout", "ack"], "success", True, True),
    (["timeout", "timeout"], "timeout", False, False),
    (["declined"], "declined", False, False),
    (["missing"], "no pictures", False, False),
    (["unlocked"], "unlocked", False, False),
    (["ack"], "cancel", False, False),
    (["ack"], "stop", True, False),
    (["ack"], "stall", True, False),
    (["ack"], "abandoned", True, False),
])
def test_camera_first(tmp_path, monkeypatch, capsys, library, cases, scenario, code, passed):
    probe = adaptive.AdaptiveView(library)
    rig = Rig(probe, cases, scenario)
    monkeypatch.setattr(link, "load_key", lambda: b"p"*32)
    monkeypatch.setattr(link, "short_key", lambda *_: KEY)
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: "192.168.7.19")
    monkeypatch.setattr(link.socket, "socket", lambda *_: nullcontext(rig))
    monkeypatch.setattr(link.time, "monotonic", lambda: rig.now)
    monkeypatch.setattr(link.select, "select", rig.select)
    monkeypatch.setattr(view, "PanVideo", Video)
    monkeypatch.setattr("builtins.input", lambda _: "VIEW")
    link.main(tmp_path, status_factory=rig.open, probe=probe)
    file, = tmp_path.iterdir()
    text = file.read_text()
    result = json.loads(text)
    assert len(cases) == len(rig.calls) == len(result["camera_openings"])
    opening = result["camera_openings"][-1]
    assert opening["auth_ms"] == result["authenticated_ms"]
    assert opening["received_datagrams"] == result["panel"]["transport"]["received_datagrams"]
    for cam, info in zip(rig.calls, result["camera_openings"]):
        assert cam.closed and cam.left and not cam.streaming
        assert info["control_packets"] == 0
        assert info["preview_requested"] == ("app/cmd/vt/set_mode_req" in cam.commands)
        assert set(cam.commands) <= {"app/cmd/vt/status_req", "app/cmd/vt/set_mode_req",
                                     "app/cmd/vt/req_iframe"}
        if cam.case == "timeout":
            assert info["timeout"] and info["code_ms"] is None and not cam.commands
            assert info["received_datagrams"] == 3
            assert info["auth_ms"] is None and info["first_picture_after_auth_ms"] is None
        elif info["code_ms"] is not None:
            assert 1200 <= info["first_picture_after_auth_ms"] <= info["code_ms"]-info["auth_ms"]
        elif cam.case == "missing":
            assert info["auth_ms"] is not None and info["first_picture_after_auth_ms"] is None
    assert all(key not in text for key in (SID, KEY.decode(), "PRIVATE", "192.168.7."))
    assert result["rc_hb_tx"] == 0 and result["motion_authorized"] is False
    output = capsys.readouterr().out
    assert output.count("in Beni Pan. Choose Connect") == int(code)
    assert output.count("owner timeout at") == cases.count("timeout")
    assert ("seven-second setup window" in output) == (scenario == "slow owner")
    assert "PRIVATE" not in output
    assert result["complete"] is passed
    if passed:
        assert result["adaptive"]["steps"] == 3000 and result["panel"]["receipts"] > 200
        assert result["adaptive"]["adaptive"]["crossings"] == 2
    elif scenario == "slow owner":
        # The passive viewer can authenticate in its eighth second and show
        # pictures, but status missed the separate two-second coverage gate.
        assert 7000 < opening["auth_ms"] < 8000
        assert result["headset_complete"] and result["panel"]["receipts"] > 200
        assert result["base"]["coverage_issues"] == ["body", "mode", "power"]
    elif scenario != "stop":
        assert result["panel"]["submitted"] == result["adaptive"]["steps"] == 0

@pytest.mark.parametrize("cases,answers,complete", [
    (["missing", "automatic"], ["VIEW", "VIEW PILOT"], True),
    (["automatic"], ["VIEW PILOT"], True),
    (["automatic"], ["VIEW"], True),
    (["missing", "missing"], ["VIEW","VIEW PILOT"], False),
    (["missing"], ["VIEW",""], False),
    (["missing"], ["VIEW PILOT"], False),
    (["declined"], ["VIEW"], False),
    (["unlocked"], ["VIEW"], False),
    (["timeout"], ["VIEW PILOT"], False),
])
def test_free_look_camera_handoff(tmp_path,monkeypatch,library,cases,answers,complete):
    probe = adaptive.FreeLookView(library)
    rig = Rig(probe, cases, "success")
    monkeypatch.setattr(link, "load_key", lambda: b"p"*32)
    monkeypatch.setattr(link, "short_key", lambda *_: KEY)
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: "192.168.7.19")
    monkeypatch.setattr(link.socket, "socket", lambda *_: nullcontext(rig))
    monkeypatch.setattr(link.time, "monotonic", lambda: rig.now)
    monkeypatch.setattr(link.select, "select", rig.select)
    monkeypatch.setattr(view, "PanVideo", Video)
    responses = iter(answers)
    monkeypatch.setattr("builtins.input", lambda _: next(responses))
    link.main(tmp_path, status_factory=rig.open, probe=probe)
    assert not list(responses)
    file, = tmp_path.iterdir()
    report = json.loads(file.read_text())
    assert len(rig.calls) == len(cases) == len(report["camera_openings"])
    assert report["complete"] is complete
    assert report["rc_hb_tx"] == 0 and report["motion_authorized"] is False
    for cam, info, answer in zip(rig.calls, report["camera_openings"], answers):
        assert cam.closed and cam.left and not info["control_packets"]
        assert info["pilot_handoff"] == (answer == "VIEW PILOT")
        assert info["preview_requested"] == ("app/cmd/vt/set_mode_req" in cam.commands)
        if info["pilot_handoff"]:
            assert "app/cmd/vt/set_mode_req" not in cam.commands
    if complete:
        assert report["panel"]["receipts"] > 200
        assert report["first_pan"]["result"] == "simulation only"
        assert not probe.observations and probe.status.samples is None
        assert report["panel"]["transport"]["start_requested"] is False
        assert 0 <= report["camera_openings"][-1]["first_picture_after_auth_ms"] < 1200
        assert rig.calls[-1].streaming
    else:
        assert report["first_pan"]["result"] == "skipped"
        assert not rig.asks and report["panel"]["submitted"] == 0
