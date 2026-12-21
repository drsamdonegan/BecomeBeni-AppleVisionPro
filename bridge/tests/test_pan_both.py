"""Two authenticated links on a virtual clock. No device sockets or owner files."""
import json
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import check_pan_link as link, paired_runtime
from benibridge.check_pan_both import StatusCheck, packet_gaps, status_only
from benibridge.feedback import MODE, POWER, ROBOT
from benibridge.pan_trial import Headset, Stop
from test_folded_pan import BODY, KEY, MANUAL, PEER, POWER_INFO, SID, encode, packet


def test_packet_gaps_count_only_shared_stale_time_without_double_counting():
    timing = SimpleNamespace(replies=[(0., .01, False), (.05, .14, False), (.17, .18, False)])
    gaps = packet_gaps([.01, .03, .16, .19], timing, .30, 0.)
    assert gaps == [
        dict(start_ms=30., end_ms=160., gap_ms=130., pose_over_75_ms=85.),
        dict(start_ms=190., end_ms=300., gap_ms=110., pose_over_75_ms=55.)]
    assert not packet_gaps([], timing, .30, 0.)


class Both:
    time_limit = 69

    def __init__(self):
        if not paired_runtime.ROOT.exists():
            pytest.skip("optional pinned transport missing")
        self.core, _ = paired_runtime.load()
        app, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
        identity = app, b"t"*16, dev.public_key().public_bytes_raw()
        self.now = 50.
        self.incoming, self.outgoing, self.topics = [], [], []
        self.device = self.core.FakeBeni(self.incoming.append, dev,
                                         app.public_key().public_bytes_raw(), identity[1])
        sample = self.device._sample

        def record(topic, payload):
            self.topics.append(topic)
            sample(topic, payload)

        self.device._sample = record
        self.sent = []
        self.robot = SimpleNamespace(send=self.send)
        self.status = StatusCheck(self.robot, identity, self)
        self.head = Headset(KEY, tracking=True, smooth=True)
        self.check = link.LinkCheck()
        self.report = {}
        self.pending = [packet("hello")]
        self.last_sample = 0
        self.waited = False
        self.endpoint = ""
        self.scenario = ""

    def send(self, data):
        self.sent.append(data)
        self.outgoing.append(data)

    def receive(self, sock):
        assert sock is self.robot
        return self.incoming.pop(0), None, round(self.now*1e9)

    def getsockname(self):
        return ("192.168.7.19", 47818)

    def recvfrom(self, _):
        return self.pending.pop(0), PEER

    def sendto(self, data, peer):
        assert peer == PEER
        _, _, _, index, token, phase = data[:-32].decode().split()
        if phase in ("smoothDone", "halt"):
            self.endpoint = phase
            return
        if not self.waited:
            assert self.status.viewer is None and phase == "smoothWait"
            self.pending.append(packet(f"pose {index} {token} swait"))
            self.waited = True
            return
        if self.scenario == "cancel" or self.scenario == "stop" and self.now > 54.:
            self.pending.append(packet("stop"))
            return
        if self.scenario == "late-stop" and self.now > 66.39:
            if self.now >= 66.69:
                self.pending.append(packet("stop"))
            return
        if self.scenario == "slow" and 54. <= self.now < 54.2:
            return
        yaw = 0 if phase in ("smoothCenter", "smoothWait") else (
            60 if self.check.stage == "right" else -60)
        self.pending.append(packet(f"pose {index} {token} s{yaw}"))

    def select(self, readers, *_):
        self.now += .003
        assert self.now < self.time_limit
        if self.check.start is None:
            assert self.robot not in readers and not self.outgoing
        while self.outgoing:
            self.device.on_dgram(self.outgoing.pop(0))
        if self.status.viewer and self.status.viewer.was_ready and self.now-self.last_sample >= .1:
            self.last_sample = self.now
            if self.scenario == "disconnect" and self.now > 54:
                self.incoming.append(self.core.UCP_LEAVE)
            velocity = int(self.scenario != "steady" and 55. <= self.now < 55.1)
            if self.scenario == "late-stop":
                velocity = int(52.38 <= self.now < 52.48)
            locked = int(self.scenario != "unlock" or self.now < 54)
            for topic, fields in ((ROBOT, dict(BODY, velocity=velocity)),
                                  (MODE, dict(MANUAL, is_locked=locked)), (POWER, POWER_INFO)):
                if self.scenario == "gap" and topic == MODE and 54. <= self.now < 54.4:
                    continue
                raw = encode(self.status.guard, topic, fields)
                body = self.device.chan.seal(raw, topic=self.core.aad_suffix(topic))
                self.device._put(topic, self.core.env_sealed(body))
        ready = [self] if self.pending else []
        if self.incoming:
            ready.append(self.robot)
        return ready, [], []

    def check_topics(self, ucp):
        assert not getattr(ucp, "on_media", None)
        assert self.topics == [self.core.TOPIC_SEC_APP]*2

    def run(self, monkeypatch, scenario):
        self.scenario = scenario
        with monkeypatch.context() as patch:
            patch.setattr(link.select, "select", self.select)
            patch.setattr(link.time, "monotonic", lambda: self.now)
            try:
                link.session(self, self.head, MagicMock(), self.check, self.report,
                             status=self.status)
            finally:
                while self.outgoing:
                    self.device.on_dgram(self.outgoing.pop(0))
                assert not self.status.guard.started
                assert self.report["rc_hb_tx"] == 0
                assert SID not in json.dumps(self.report)
                if self.status.viewer:
                    ucp = self.status.viewer.core.ucp
                    assert ucp.hb_payload is None
                    self.check_topics(ucp)
                    assert self.device.creds is self.device.prov is None
                    assert not self.device.ucp.st.get("deliver_err")
                    assert self.core.UCP_LEAVE in self.sent
        return self.report


@pytest.fixture
def both():
    return Both()


def test_both_links_measure_both_gestures_without_motion(monkeypatch, both):
    result = both.run(monkeypatch, "")
    assert result["complete"] and result["robot_session"] and both.endpoint == "smoothDone"
    assert result["peaks_tenths"] == dict(right=60, left=60)
    assert result["actual"]["accepted_angles"] > 500
    assert result["base"]["body_reports"] >= 160
    assert result["base"]["speed_events"][0]["context"] == "zero before and after"
    assert not result["base"]["coverage_issues"]
    assert not result["pose_windows"][0]["expired"]


def test_delayed_headset_gaps_visible_with_robot_still_streaming(monkeypatch, both):
    result = both.run(monkeypatch, "slow")
    assert result["complete"] and result["actual"]["over_limit_intervals"] == 1
    event, = result["pose_windows"]
    assert event["expired"] and event["age_ms"] >= 200 and 3900 < event["issued_ms"] < 4000
    assert result["base"]["body_gap_ms"] < 110


def test_status_gap_marks_incomplete_even_when_headset_finishes(monkeypatch, both):
    result = both.run(monkeypatch, "gap")
    assert result["headset_complete"] and not result["complete"]
    assert result["base"]["coverage_issues"] == ["mode"]


@pytest.mark.parametrize("scenario,reason", [("stop", "Stopped by headset"),
                                            ("disconnect", "Lost paired session"),
                                            ("unlock", "is_locked")])
def test_stop_releases_both_links_and_keeps_partial_data(monkeypatch, both, scenario, reason):
    with pytest.raises(RuntimeError, match=reason):
        both.run(monkeypatch, scenario)
    assert not both.report["complete"] and both.endpoint == "halt"
    assert both.report["base"]["samples"] and both.report["actual"]["accepted_angles"]


def test_stop_before_begin_never_contacts_robot(monkeypatch, both):
    with pytest.raises(Stop, match="Stopped by headset"):
        both.run(monkeypatch, "cancel")
    assert not both.sent and not both.report["robot_session"]
    assert not both.report["complete"] and not both.report["pose_windows"]


def test_headset_only_word_cannot_open_combined_session(monkeypatch, tmp_path):
    monkeypatch.setattr(link, "load_key", lambda: b"b"*32)
    monkeypatch.setattr("builtins.input", lambda _: "LINK")
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: pytest.fail("route lookup"))
    link.main(tmp_path, status_factory=status_only)
    assert not list(tmp_path.iterdir())
