"""Passive camera-load trials with a simulated Beni and a synthetic bitstream."""
import json
import pytest
from test_pan_probe import Timing
from test_folded_pan import packet
from benibridge.check_pan_load import CameraStatus, LoadProbe, Stop
from benibridge import check_pan_link as link


class LoadRun(Timing):
    probe_type = LoadProbe
    time_limit = 88

    def __init__(self):
        super().__init__()
        self.status = CameraStatus(self.robot, self.status.identity, self)
        self.check.prepare(self.status)
        self.requests = []
        self.last_frame = 0.
        self.streaming = False
        sample = self.device._sample

        def camera(topic, payload):
            if topic == self.core.TOPIC_SEC_APP:
                return sample(topic, payload)
            from nebi.catalog.registry import CATALOG
            kind, body = self.core.env_parse(payload)
            assert kind == "sealed"
            plain = self.device.chan.open(body, topic=self.core.aad_suffix(topic))
            msg = CATALOG.get_proto_class(topic.removeprefix("app")).FromString(plain)
            mode = msg.data.mode if topic.endswith("set_mode_req") else None
            if mode is not None:
                self.streaming = bool(mode)
            self.requests.append((topic, mode, self.now-self.check.start))
            if self.scenario in ("declined", "ack") and topic.endswith("_req") and mode != 0:
                response = topic.removeprefix("app").removesuffix("_req") + "_rsp"
                rsp = CATALOG.get_proto_class(response)()
                rsp.header.seq_num = msg.header.seq_num
                if mode is None:
                    rsp.data.ready = 0
                else:
                    rsp.data.ret_code = 1 if self.scenario == "declined" else 0
                    self.streaming = not rsp.data.ret_code
                dest = "device" + response
                self.device._put(dest, self.core.env_sealed(self.device.chan.seal(
                    rsp.SerializeToString(), topic=self.core.aad_suffix(dest))))
        self.device._sample = camera

    def check_topics(self, ucp):
        assert ucp.on_media and self.topics == [self.core.TOPIC_SEC_APP]*2
        assert all(t >= 10 and name in ("app/cmd/vt/status_req", "app/cmd/vt/set_mode_req",
                                         "app/cmd/vt/req_iframe") for name, _, t in self.requests)
        assert not self.streaming

    def select(self, *args):
        ready = super().select(*args)
        if self.scenario == "gap" and 68 < self.now < 68.4:
            ready[0][:] = [sock for sock in ready[0] if sock is not self.robot]
        if (self.streaming or self.scenario == "auto" and self.now > 60.5) and (
                self.now-self.last_frame >= .04 and self.scenario != "missing"
                and not (self.scenario == "stall" and 75 < self.now < 76)):
            self.last_frame = self.now
            viewer = self.status.viewer
            viewer.core.ucp.on_media(1, b"\0\0\1\x26\1\x80PRIVATE_PICTURE",
                                     viewer.more_bit if self.scenario == "partial" else 0)
        return ready

    def sendto(self, data, peer):
        if self.scenario in ("before", "during") and self.now > (58 if self.scenario == "before" else 72):
            self.pending.append(packet("stop"))
            return
        super().sendto(data, peer)


@pytest.mark.parametrize("scenario", ["steady", "stall", "ack", "auto", "gap"])
def test_camera_load(monkeypatch, scenario):
    t = LoadRun()
    r = t.run(monkeypatch, scenario)
    t.check.finish(t.head, r)
    assert t.endpoint == "probeDone"
    assert t.requests[0][0] == "app/cmd/vt/status_req"
    assert 10 <= t.requests[0][2] < 10.2
    modes = [mode for _, mode, _ in t.requests if mode is not None]
    if scenario == "auto":
        assert not modes
    else:
        assert modes == [1, 0]
        assert t.requests[1][2]-t.requests[0][2] >= 1.19
    info = r["camera_load"]
    assert info["status_requested"] and info["version"] == 2
    assert info["camera_load_verified"] == (scenario != "stall")
    assert r["complete"] == info["comparison_complete"] == (scenario not in ("stall", "gap"))
    if scenario == "ack":
        assert info["start_reply"] == info["status_reply"] == 0
    assert "PRIVATE_PICTURE" not in json.dumps(r)
    assert all(row["scored_ms"] == 7800 for row in info["blocks"])
    assert info["blocks"][0]["pictures"] == 0
    assert info["transport"]["power_samples"] > 0
    assert info["transport"]["ranges_raw"]["soc"] == (72, 72)
    for block in info["blocks"][1:]:
        joint = block["joint_delivery"]
        assert joint["neither_recent_ms"] + joint["only_picture_recent_ms"] == pytest.approx(
            block["stale_ms_75"], abs=.11)
    if scenario == "steady":
        assert all(row["pictures"] > 170 for row in info["blocks"][1:])
    if scenario == "stall":
        assert info["blocks"][2]["max_picture_gap_ms"] > 990
        assert any(g["gap_ms"] > 990 for g in info["picture_gaps_over_75_ms"])


@pytest.mark.parametrize("scenario", ["before", "during", "inactive"])
def test_abort(monkeypatch, scenario):
    t = LoadRun()
    with pytest.raises(Stop):
        t.run(monkeypatch, scenario)
    t.check.finish(t.head, t.report)
    assert not t.report["complete"] and not t.report["camera_load"]["comparison_complete"]
    if scenario == "during":
        assert t.requests[-1][1] == 0
    else:
        assert not t.requests


@pytest.mark.parametrize("scenario, message", [
    ("declined", "declined"), ("missing", "No video bytes"), ("partial", "without a complete")])
def test_start_failure(monkeypatch, scenario, message):
    t = LoadRun()
    with pytest.raises(Stop, match=message):
        t.run(monkeypatch, scenario)
    t.check.finish(t.head, t.report)
    info = t.report["camera_load"]
    assert not info["comparison_complete"] and not info["pictures"]
    assert info["start_requested"] and not t.report["rc_hb_tx"]
    assert "PRIVATE_PICTURE" not in json.dumps(t.report)
    if scenario == "declined":
        assert info["start_reply"] == 1 and t.requests[-1][1] == 1
    else:
        assert info["key_requests"] == 3 and t.requests[-1][1] == 0
        assert bool(info["video_bytes"]) == (scenario == "partial")
        assert 18 <= t.now - t.check.start < 18.2


def test_explicit_consent(monkeypatch, tmp_path):
    monkeypatch.setattr(link, "load_key", lambda: b"k"*32)
    monkeypatch.setattr("builtins.input", lambda _: "RADIO")
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: pytest.fail("network access"))
    link.main(tmp_path, status_factory=lambda *_: pytest.fail("camera access"), probe=LoadProbe())
    assert not list(tmp_path.iterdir())


def test_joint_window_counts_carryover_overlap_and_late_reply():
    from benibridge.check_pan_load import combined_timing
    # Head [0,50], [100,155] and an expired reply. Video [0,25], [50,145].
    reply = [(-.025, -.005, False), (.080, .100, False), (.110, .190, False)]
    row = combined_timing(reply, [-.05, .05, .07], 0, .2)
    assert row == dict(limit_ms=75, both_recent_ms=70, longest_both_recent_ms=45,
                       only_head_recent_ms=35, only_picture_recent_ms=50, neither_recent_ms=45)


def test_joint_window_full_silence_or_complete_delivery():
    from benibridge.check_pan_load import combined_timing
    frames = [i*.020 for i in range(50)]
    replies = [(t, t+.005, False) for t in frames]
    assert combined_timing([], [], 0, 1)["neither_recent_ms"] == 1000
    assert combined_timing([], frames, 0, 1)["only_picture_recent_ms"] == 1000
    assert combined_timing(replies, [], 0, 1)["only_head_recent_ms"] == 995
    assert combined_timing(replies, frames, 0, 1)["longest_both_recent_ms"] == 995


@pytest.mark.parametrize("soc", [22, 25, 26])
def test_combined_power_reserve(monkeypatch, soc):
    from test_pan_both import POWER_INFO
    monkeypatch.setitem(POWER_INFO, "soc", soc)
    monkeypatch.setitem(POWER_INFO, "power_bits", 1)
    t = LoadRun()
    if soc < 26:
        with pytest.raises(Stop, match="Power status"):
            t.run(monkeypatch, "ack")
        assert not any(mode is not None for _, mode, _ in t.requests)
    else:
        t.run(monkeypatch, "ack")
    t.check.finish(t.head, t.report)
    info = t.report["camera_load"]
    assert info["comparison_complete"] == (soc >= 26)
    assert info["transport"]["ranges_raw"]["soc"] == (soc, soc)
    assert info["transport"]["external_samples"] > 0
    assert info["transport"]["charging_samples"] == 0
    assert t.report["rc_hb_tx"] == 0


def test_stop_from_setup_after_179_challenges(monkeypatch, capsys):
    class Waiting(LoadRun):
        def sendto(self, data, peer):
            _, _, _, index, token, phase = data[:-32].decode().split()
            if phase == "halt":
                return
            assert phase == "probeWait"
            if int(index) == 179:
                self.pending.append(packet(f"meter user {index} 0 0 0 0 0"))
            else:
                self.pending.append(packet(f"pose {index} {token} pwait"))

    t = Waiting()
    with pytest.raises(Stop, match="user"):
        t.run(monkeypatch, "setup_stop")
    t.check.finish(t.head, t.report)
    result = t.report["camera_load"]
    assert t.report["probe"]["stop_reason"] == "user"
    assert result["wait_replies"] == 178 and not result["started"]
    assert not result["camera_session_attempted"] and not t.sent and not t.requests
    output = capsys.readouterr().out
    assert output.count("CONNECTED") == 1 and "CHECK DID NOT START" in output
    assert "STARTED" not in output and "FIRST PICTURE" not in output


def test_load_progress_requires_real_transitions(monkeypatch, capsys):
    t = LoadRun()
    r = t.run(monkeypatch, "ack")
    t.check.finish(t.head, r)
    result = r["camera_load"]
    assert result["wait_replies"] == 1 and result["started"] and result["camera_session_attempted"]
    output = capsys.readouterr().out
    names = ["CONNECTED ·", "STARTED ·", "CAMERA ·", "FIRST PICTURE ·"]
    assert all(output.count(name) == 1 for name in names)
    assert [output.index(name) for name in names] == sorted(output.index(name) for name in names)
