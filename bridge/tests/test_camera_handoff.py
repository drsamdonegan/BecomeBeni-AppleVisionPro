"""Exercise the camera handoff on a virtual clock and in-memory datagrams."""
from contextlib import contextmanager
import json
from types import SimpleNamespace

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography", minversion="44")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey
from nebi.catalog.registry import CATALOG

from benibridge import check_camera_handoff as check, paired, paired_runtime
from benibridge.feedback import MODE, POWER, ROBOT


@pytest.fixture(autouse=True)
def no_real_controller(monkeypatch):
    detector = check.standing_nod_open
    monkeypatch.setattr(check, "standing_nod_open", lambda: False)
    return detector


class Camera:
    def __init__(self, core, identity, key, clock, case):
        self.core, self.clock, self.case = core, clock, case
        self.rx, self.commands = [], []
        self.last_status = self.last_frame = self.replies = 0
        self.streaming = self.closed = self.left = False
        self.device = core.FakeBeni(self.rx.append, key, identity[0].public_key().public_bytes_raw(), identity[1])
        self.original = self.device._sample
        self.device._sample = self.sample

    def publish(self, topic, seq=None, **values):
        msg = CATALOG.get_proto_class(topic.removeprefix("device"))()
        if seq is not None:
            msg.header.seq_num = seq
        for field, value in values.items():
            setattr(msg.data, field, value)
        sealed = self.device.chan.seal(msg.SerializeToString(), topic=self.core.aad_suffix(topic))
        self.device._put(topic, self.core.env_sealed(sealed))

    def sample(self, topic, payload):
        if topic == self.core.TOPIC_SEC_APP:
            return self.original(topic, payload)
        kind, body = self.core.env_parse(payload)
        assert kind == "sealed"
        plain = self.device.chan.open(body, topic=self.core.aad_suffix(topic))
        msg = CATALOG.get_proto_class(topic.removeprefix("app")).FromString(plain)
        self.commands.append(topic)
        if topic == "app/cmd/vt/set_mode_req":
            self.streaming = bool(msg.data.mode) and self.case != "declined"
            self.publish("device/cmd/vt/set_mode_rsp", msg.header.seq_num, ret_code=int(self.case == "declined"))

    def connect(self, address):
        assert address == ("192.168.7.1", 9007)

    def settimeout(self, timeout):
        assert timeout > 0

    def send(self, data):
        assert not self.closed
        self.left |= data == self.core.UCP_LEAVE
        self.device.on_dgram(data)

    def recv(self, size):
        self.clock.now += .003
        now = self.clock.now
        if self.case == "timeout_empty" and self.replies >= 1:  # sync ACK only
            raise TimeoutError
        if self.case in ("timeout", "timeout_video") and self.replies >= 4:
            if self.case == "timeout_video" and self.replies == 4:
                self.replies += 1
                ucp = self.device.ucp
                return self.core.ucp_segment(b"PRIVATE_FRAME", flags=5, sn=ucp.snd_nxt, una=ucp.rcv_nxt)
            raise TimeoutError
        if self.commands and now-self.last_status >= .1:
            self.last_status = now
            self.publish(ROBOT, robot_state=0, velocity=0, pitch_angle=-11,
                         roll_angle=-4, gimbal_angle=-337, abnormal_flags=0)
            self.publish(MODE, current_mode=1, sub_mode=0, is_locked=int(self.case != "unlocked"),
                         is_paused=0, ego_active=0, sub_mode_state=bytes(14))
            self.publish(POWER, soc=55, power_bits=0, abnormal_flags=0)
        if self.streaming and self.case == "ack" and now-self.last_frame >= .04:
            self.last_frame = now
            ucp = self.device.ucp
            self.rx.append(self.core.ucp_segment(b"\0\0\1\x26\1\x80PRIVATE_FRAME",
                                                flags=5, sn=ucp.snd_nxt, una=ucp.rcv_nxt))
            ucp.snd_nxt = (ucp.snd_nxt + 1) & 0xffff
        if not self.rx:
            raise TimeoutError
        self.replies += 1
        return self.rx.pop(0)


@pytest.mark.parametrize("cases,answer,expected", [
    (["ack"], None, "Camera working on first"),
    (["declined"], None, "Beni declined"),
    (["unlocked"], None, "Manual folded mode unconfirmed"),
    (["missing", "ack"], "LIVE", "Camera working after"),
    (["missing", "missing"], "LIVE", "Pilot showed video"),
    (["missing"], "NONE", "No changing video"),
    (["missing"], "", "Stopped after first"),
    (["missing"], "changed", "Mac route changed"),
    (["timeout", "ack"], None, "Camera working before Pilot after one connection retry"),
    (["timeout", "timeout"], None, "Beni owner connection timed out twice"),
    (["timeout_empty", "timeout_video"], None, "Beni owner connection timed out twice"),
    (["timeout", "missing", "timeout", "ack"], "LIVE", "Camera working after Pilot after one"),
])
def test_handoff(monkeypatch, tmp_path, capsys, cases, answer, expected):
    if not paired_runtime.ROOT.exists():
        pytest.skip("optional pinned transport missing")
    core, _ = paired_runtime.load()
    key = X25519PrivateKey.generate()
    identity = X25519PrivateKey.generate(), b"t"*16, key.public_key().public_bytes_raw()
    clock = SimpleNamespace(now=50.)
    calls = []
    route = ["192.168.7.19"]

    def prompt(_):
        if not calls:
            return "CHECK"
        assert answer is not None and calls[-1].closed and calls[-1].left
        if answer == "changed":
            route[0] = "192.168.7.12"
            return "LIVE"
        return answer

    @contextmanager
    def connect(*args, **kwargs):
        if calls:
            assert calls[-1].closed and calls[-1].left
            assert clock.now - calls[-1].ended >= 5
        cam = Camera(core, identity, key, clock, cases[len(calls)])
        calls.append(cam)
        try:
            yield cam
        finally:
            cam.closed = True
            cam.ended = clock.now

    monkeypatch.setattr("builtins.input", prompt)
    monkeypatch.setattr(check.pilot, "route_source", lambda *_: route[0])
    monkeypatch.setattr(check.time, "monotonic", lambda: clock.now)
    monkeypatch.setattr(check.time, "sleep", lambda t: setattr(clock, "now", clock.now+t))
    monkeypatch.setattr(paired, "load_pair", lambda *_: identity)
    monkeypatch.setattr(paired.socket, "socket", connect)
    code = check.run(tmp_path)
    output = capsys.readouterr().out
    assert "PRIVATE" not in output
    file, = tmp_path.iterdir()
    data = json.loads(file.read_text())
    assert data["result"].startswith(expected), data["result"]
    assert code == int(not expected.startswith("Camera working"))
    assert len(calls) == len(data["sessions"]) == len(cases)
    assert file.stat().st_mode & 0o777 == 0o600 and "PRIVATE" not in file.read_text()
    assert data["motion_authorized"] is False and route[0] not in file.read_text()
    assert data["pilot_live"] is {"LIVE": True, "changed": True, "NONE": False}.get(answer)
    for cam, row in zip(calls, data["sessions"]):
        assert cam.closed and cam.left and not cam.streaming and row["rc_hb_tx"] == 0
        assert set(cam.commands) <= {"app/cmd/vt/status_req", "app/cmd/vt/set_mode_req", "app/cmd/vt/req_iframe"}
        if cam.case.startswith("timeout"):
            assert not cam.commands and row["owner_timeout"] and not row["authenticated"]
            datagrams, headers, detail = {
                "timeout_empty": (0, 0, "No datagrams counted."),
                "timeout": (3, 0, "Datagrams arrived without video channel headers."),
                "timeout_video": (4, 1, "Video channel headers arrived without authenticated pictures."),
            }[cam.case]
            assert row["owner_timeout_detail"] == detail
            assert (row["received_datagrams"], row["video_headers"], row["pictures"]) == (datagrams, headers, 0)
            assert (f"Owner timeout · handshake {row['handshake_state']} · datagrams {datagrams}"
                    f" · video headers {headers} · pictures 0. {detail}") in output
        elif cam.case == "ack":
            assert "owner_timeout_detail" not in row
            assert row["start_ms"] >= 1200 and row["first_picture_ms"] is not None
            assert row["outcome"] == "Sustained pictures"
        elif cam.case == "missing":
            assert row["start_reply"] == 0 and row["first_picture_ms"] is None
        elif cam.case == "declined":
            assert row["start_reply"] == 1 and data["interrupted"]


def test_handoff_cancel(monkeypatch, tmp_path):
    monkeypatch.setattr("builtins.input", lambda *_: "TURNS")
    monkeypatch.setattr(check.pilot, "route_source", lambda *_: pytest.fail("network"))
    assert check.run(tmp_path) == 1 and not list(tmp_path.iterdir())


@pytest.mark.parametrize("fault", ["10.2.21.16", "192.168.7.1", "192.168.7.0", "192.168.7.255",
                                   "0.0.0.0", "invalid", OSError("private"), ValueError("private")])
def test_missing_route_no_session(monkeypatch, tmp_path, capsys, fault):
    def route(*args):
        if isinstance(fault, Exception):
            raise fault
        return fault

    answers = iter(["CHECK", ""])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    monkeypatch.setattr(check.pilot, "route_source", route)
    monkeypatch.setattr(check.time, "sleep", lambda _: None)
    monkeypatch.setattr(check, "preview", lambda *_: pytest.fail("camera"))
    assert check.run(tmp_path) == 1
    saved = next(tmp_path.iterdir()).read_text()
    report = json.loads(saved)
    assert report["sessions"] == [] and not report["pilot_live"]
    assert report["result"] == "Stopped while waiting for Beni Wi-Fi"
    assert report["route_checks"][0]["unavailable"] == 31
    assert "no stable route" in capsys.readouterr().out
    assert "private" not in saved and "10.2.21.16" not in saved


@pytest.mark.parametrize("timeout", [True, False])
def test_route_recovers_after_interruption(monkeypatch, tmp_path, timeout):
    ip = "192.168.7.19"
    probes = iter((["10.2.21.16"]*31 if timeout else []) + [ip]*5 + ["0.0.0.0"] + [ip]*6)
    prompts = iter(["CHECK", "RETRY"] if timeout else ["CHECK"])
    delays = []
    def preview(address, row):
        assert address == "192.168.7.1"
        assert delays == [1]*(41 if timeout else 11)
        row.update(outcome="Sustained pictures")

    monkeypatch.setattr("builtins.input", lambda _: next(prompts))
    monkeypatch.setattr(check.pilot, "route_source", lambda *_: next(probes))
    monkeypatch.setattr(check.time, "sleep", delays.append)
    monkeypatch.setattr(check, "preview", preview)
    assert check.run(tmp_path) == 0
    saved = next(tmp_path.iterdir()).read_text()
    assert ip not in saved
    report = json.loads(saved)
    assert len(report["sessions"]) == 1
    assert report["route_checks"] == [dict(stage="before Pilot", unavailable=32 if timeout else 1,
                                            restarts=1, retries=int(timeout), ready=True)]


@pytest.mark.parametrize("event", ["ctrl-c", "new address", "peer closed", "lost after login", "delivery error"])
def test_never_retry_past_the_connection_boundary(monkeypatch, tmp_path, event):
    attempts = []
    def preview(address, row):
        attempts.append(row)
        if event == "lost after login":
            row.update(authenticated=True, status_requested=True)
            raise RuntimeError("Lost paired session, ending preview")
        row.update(handshake_state="closed" if event == "peer closed" else "hello",
                   authenticated=False, status_requested=False, start_requested=False,
                   rc_hb_tx=0, delivery_errors=int(event == "delivery error"))
        raise paired.OwnerSessionTimeout()

    def route():
        if attempts and event == "ctrl-c":
            raise KeyboardInterrupt()
        return "192.168.7.12" if attempts and event == "new address" else "192.168.7.19"

    monkeypatch.setattr("builtins.input", lambda _: "CHECK")
    monkeypatch.setattr(check, "camera_source", route)
    monkeypatch.setattr(check.time, "sleep", lambda _: None)
    monkeypatch.setattr(check, "preview", preview)
    assert check.run(tmp_path) == 1
    report = json.loads(next(tmp_path.iterdir()).read_text())
    assert report["interrupted"] and len(attempts) == len(report["sessions"]) == 1
    assert len(report["route_checks"]) == (2 if event in ("ctrl-c", "new address") else 1)

@pytest.mark.parametrize("when", ["at start", "during wait", "during retry"])
def test_standing_nod_excludes_camera(monkeypatch, tmp_path, when):
    checks = iter({"at start": [True], "during wait": [False, True],
                   "during retry": [False, False, True]}[when])
    def preview(address, row):
        assert when == "during retry"
        row.update(handshake_state="sync", authenticated=False, status_requested=False,
                   start_requested=False, rc_hb_tx=0, delivery_errors=0)
        raise paired.OwnerSessionTimeout()
    answers = iter(["CHECK", ""])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    monkeypatch.setattr(check, "camera_source", lambda: "192.168.7.19")
    monkeypatch.setattr(check, "standing_nod_open", lambda: next(checks))
    monkeypatch.setattr(check, "preview", preview)
    monkeypatch.setattr(check.time, "sleep", lambda _: None)
    assert check.run(tmp_path) == 1
    report = json.loads(next(tmp_path.iterdir()).read_text())
    assert report["result"].startswith("Standing Nod")
    assert len(report["sessions"]) == int(when == "during retry")


@pytest.mark.parametrize("module,blocked", [("standing_nod", True), ("standing_follow", True),
                                             ("standing_follow_stub", False), ("wide_pan", False)])
def test_standing_controller_patterns(monkeypatch, no_real_controller, module, blocked):
    import subprocess
    from types import SimpleNamespace

    real_run = subprocess.run
    def match(cmd, **kwargs):
        sample = f"python -u -m benibridge.{module} folder"
        return SimpleNamespace(returncode=real_run(["grep", "-Eq", cmd[-1]],
                                                    input=sample, text=True).returncode)
    monkeypatch.setattr(check.sys, "platform", "darwin")
    monkeypatch.setattr(check.subprocess, "run", match)
    assert no_real_controller() is blocked
