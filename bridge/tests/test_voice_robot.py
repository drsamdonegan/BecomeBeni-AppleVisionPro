"""Owner intercom, with the real paired codecs and only in-memory datagrams."""
import asyncio
import json
import os

import pytest

from benibridge import h265, paired_runtime

pytest.importorskip("cryptography", minversion="44")
pytest.importorskip("nebi")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey
from nebi.catalog.registry import CATALOG
from benibridge import voice_robot

SILENCE = b"\xf8\xff\xfe"  # 20 ms mono Opus


@pytest.fixture
def session(tmp_path, monkeypatch):
    if not paired_runtime.ROOT.exists():
        pytest.skip("optional paired transport not installed")
    wire, media = paired_runtime.load()
    app, owner = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    profile = tmp_path / "owner.json"
    profile.touch(mode=0o600)
    profile.write_text(json.dumps({
        "identity_priv": app.private_bytes_raw().hex(),
        "device_pub": owner.public_key().public_bytes_raw().hex(),
        "pair_id": pair_id.hex(),
    }))
    audio, video = [], []
    robot = voice_robot.VoiceRobot("192.168.7.1", profile, audio.append, video.append)

    class Beni(wire.FakeBeni):
        operations, frames, camera = [], [], []
        answer = "ok"
        closed = False

        def _sample(self, topic, payload):
            if topic == wire.TOPIC_SEC_APP:
                return super()._sample(topic, payload)
            kind, body = wire.env_parse(payload)
            assert kind == "sealed" and topic.startswith("app/")
            plain = self.chan.open(body, topic=wire.aad_suffix(topic))
            name = topic.removeprefix("app")
            msg = CATALOG.get_proto_class(name).FromString(plain)
            if name == "/data/audio/playback_data":
                self.frames.append(msg)
                self.ucp.ack()
                return
            assert msg.header.seq_num
            if name == "/cmd/vt/req_iframe":
                self.camera.append("key")
                return
            reply = name.removesuffix("_req") + "_rsp"
            rsp = CATALOG.get_proto_class(reply)()
            rsp.header.seq_num = msg.header.seq_num
            if name == "/cmd/vt/status_req":
                self.camera.append("query")
                rsp.data.ready = 0
            elif name == "/cmd/vt/set_mode_req":
                self.camera.append(msg.data.mode)
                rsp.data.ret_code = 0
            else:
                assert name == "/cmd/audio/op_req" and msg.data.HasField("operation_type")
                self.operations.append(msg.data.operation_type)
                if msg.data.operation_type == 0:
                    if self.answer == "silent":
                        return
                    if self.answer == "other":
                        rsp.header.seq_num += 5
                    if self.answer == "different topic":
                        reply = "/cmd/vt/set_mode_rsp"
                    if self.answer != "missing":
                        rsp.data.ret_code = 1 if self.answer == "reject" else 0
                else:
                    assert msg.data.operation_type == 1
                    rsp.data.ret_code = 1 if self.answer == "reject stop" else 0
            dest = "device" + reply
            self._put(dest, wire.env_sealed(self.chan.seal(
                rsp.SerializeToString(), topic=wire.aad_suffix(dest))))

        def segment(self, channel, packet, more=False):
            flags = wire.F_REL | (channel << 2) | (media.F_MORE if more else 0)
            sn = self.ucp.snd_nxt
            self.ucp.snd_nxt = (sn + 1) & 0xffff
            robot.datagram_received(wire.ucp_segment(packet, flags=flags, sn=sn, una=self.ucp.rcv_nxt), None)

        def sendto(self, packet):
            # Dispatch later so the fake robot cannot re-enter AppCore.request().
            if self.answer != "offline":
                asyncio.get_running_loop().call_soon(self.on_dgram, packet)

        def close(self):
            self.closed = True

    def receive(packet):
        asyncio.get_running_loop().call_soon(robot.datagram_received, packet, None)

    device = Beni(receive, owner, app.public_key().public_bytes_raw(), pair_id)

    async def endpoint(loop, constructor, *, remote_addr, family):
        assert constructor() is robot
        assert remote_addr == ("192.168.7.1", 9007)
        return device, robot

    monkeypatch.setattr(asyncio.BaseEventLoop, "create_datagram_endpoint", endpoint)
    monkeypatch.setattr(voice_robot, "_START_TIMEOUT", .10)
    monkeypatch.setattr(voice_robot, "_STOP_TIMEOUT", .10)
    yield robot, device, audio, video
    assert device.closed
    assert device.creds is None and device.prov is None
    assert not device.ucp.st.get("deliver_err")
    assert not robot._core.ucp.st.get("rc_hb_tx")
    assert robot._core.ucp.hb_payload is None


def test_intercom_and_video_share_one_owner_session(session, clip):
    robot, device, audio, video = session
    key, _ = next(h265.access_units(h265.split_nals(clip.read_bytes())))

    async def trial():
        async with robot:
            robot.check()
            device.segment(2, SILENCE)
            assert not audio and not device.operations
            with pytest.raises(RuntimeError, match="off"):
                robot.send_audio(SILENCE)
            with pytest.raises(RuntimeError, match="disabled"):
                robot._core.request("/cmd/rc", b"")
            with pytest.raises(RuntimeError, match="disabled"):
                robot._core.put_plain("unrelated", b"")
            with pytest.raises(ValueError):
                robot._core.intercom(7)
            with pytest.raises(ValueError):
                robot._core.live_video(2)
            # Advance the temporary camera startup timer without waiting 1.2 s.
            robot._preview.auth_at -= 2
            await asyncio.sleep(.06)
            assert device.camera == ["query", 1, "key"]
            assert not device.operations
            await robot.start_audio()
            await robot.start_audio()
            device.segment(1, key[:150], True)
            device.segment(2, SILENCE[:2], True)
            assert not audio and not video
            device.segment(1, key[150:])
            device.segment(2, SILENCE[2:])
            assert video == [key] and audio == [SILENCE]
            robot.request_keyframe()  # startup key request is still fresh
            robot._preview.last_refresh -= 2
            robot.request_keyframe()
            robot.request_keyframe()
            robot.begin_talk()
            robot.send_audio(SILENCE)
            robot.send_audio(SILENCE)
            robot.begin_talk()
            robot.send_audio(SILENCE)
            await robot.stop_audio()
            device.segment(2, SILENCE)
            assert audio == [SILENCE]
            assert device.operations == [0, 1]
            assert device.camera == ["query", 1, "key", "key"]
            with pytest.raises(RuntimeError, match="off"):
                robot.begin_talk()
            with pytest.raises(RuntimeError, match="off"):
                robot.send_audio(SILENCE)
            await robot.start_audio()
            robot.send_audio(SILENCE)
        await asyncio.sleep(0)
        assert device.operations == [0, 1, 0, 1]
        assert device.camera[-1] == 0
        assert len(device.frames) == 4
        for msg, seq in zip(device.frames, (0, 1, 0, 0)):
            assert not msg.HasField("header")
            fields = {field.name: value for field, value in msg.data.ListFields()}
            assert fields == dict(encoding_type=0, sample_rate=48000, channels=1, frame_duration_ms=20,
                                  timestamp=20*seq, seq_num_audio=seq, data_size=3, data=SILENCE)
        with pytest.raises(RuntimeError, match="new"):
            async with robot:
                pytest.fail("previously closed session resumed")

    asyncio.run(trial())


@pytest.mark.parametrize("reason", ["reject", "missing", "other", "different topic", "silent"])
def test_only_matching_success_can_open_mic(session, reason):
    robot, device, audio, _ = session
    device.answer = reason

    async def trial():
        async with robot:
            with pytest.raises(RuntimeError, match="intercom"):
                await robot.start_audio()
            device.segment(2, SILENCE)
            with pytest.raises(RuntimeError, match="off"):
                robot.send_audio(SILENCE)
            assert not audio and not device.frames
        assert device.operations == [0, 1]

    asyncio.run(trial())


def test_stop_cancels_unanswered_start_without_waiting_for_timeout(session, monkeypatch):
    robot, device, audio, _ = session
    device.answer = "silent"
    monkeypatch.setattr(voice_robot, "_START_TIMEOUT", 5)

    async def trial():
        async with robot:
            start = asyncio.create_task(robot.start_audio())
            await asyncio.sleep(.01)
            device.segment(2, SILENCE)
            await robot.stop_audio()
            with pytest.raises(RuntimeError, match="cancelled"):
                await asyncio.wait_for(start, .1)
            device.segment(2, SILENCE)
            assert not audio and device.operations == [0, 1]

    asyncio.run(trial())


def test_bad_audio_and_partial_frame_across_mute(session):
    robot, device, audio, _ = session

    async def trial():
        async with robot:
            await robot.start_audio()
            for bad in (b"", b"x" * 961, b"\xf0", b"\xfc\xff\xfe", b"\xff"):
                with pytest.raises(ValueError):
                    robot.send_audio(bad)
            device.segment(2, b"\xf0")
            device.segment(2, SILENCE[:1], True)
            await robot.stop_audio()
            await robot.start_audio()
            device.segment(2, SILENCE)
            assert audio == [SILENCE] and not device.frames
        assert device.operations == [0, 1, 0, 1]

    asyncio.run(trial())


@pytest.mark.parametrize("failure", ["idle", "leave", "expired audio", "control"])
def test_lost_or_unsafe_link_rejects_playback(session, failure):
    robot, device, _, _ = session
    wire, _ = paired_runtime.load()

    async def trial():
        with pytest.raises(RuntimeError):
            async with robot:
                await robot.start_audio()
                endpoint = robot._core.ucp
                if failure == "idle":
                    endpoint.last_rx -= 2
                elif failure == "leave":
                    robot.datagram_received(wire.UCP_LEAVE, None)
                elif failure == "control":
                    endpoint.hb_payload = lambda: pytest.fail("control hook invoked")
                else:
                    robot.send_audio(SILENCE)
                    robot._sent[next(iter(robot._sent))] -= 1
                try:
                    with pytest.raises(RuntimeError):
                        robot.send_audio(SILENCE)
                    robot.check()
                finally:
                    endpoint.hb_payload = None
        await asyncio.sleep(0)
        assert len(device.frames) == (1 if failure == "expired audio" else 0)

    asyncio.run(trial())


@pytest.mark.parametrize("address", ("127.0.0.1", "0.0.0.0", "example.org", "8.8.8.8"))
def test_invalid_address_fails_before_loading_identity(address, tmp_path):
    with pytest.raises(ValueError):
        voice_robot.VoiceRobot(address, tmp_path / "missing", list.append, list.append)


def test_cancel_pending_start_releases_robot_mic(session, monkeypatch):
    robot, device, audio, _ = session
    device.answer = "silent"
    monkeypatch.setattr(voice_robot, "_START_TIMEOUT", 5)

    async def trial():
        async with robot:
            start = asyncio.create_task(robot.start_audio())
            await asyncio.sleep(.01)
            start.cancel()
            with pytest.raises(asyncio.CancelledError):
                await start
            device.segment(2, SILENCE)
            assert not audio and device.operations == [0, 1]

    asyncio.run(trial())


def test_rejected_stop_mutes_immediately_and_retries_only_on_cleanup(session, clip):
    robot, device, audio, video = session
    key, _ = next(h265.access_units(h265.split_nals(clip.read_bytes())))

    async def trial():
        async with robot:
            device.segment(1, key)
            robot._preview.auth_at -= 2
            await robot.start_audio()
            device.answer = "reject stop"
            with pytest.raises(RuntimeError, match="declined"):
                await robot.stop_audio()
            device.segment(2, SILENCE)
            with pytest.raises(RuntimeError, match="off"):
                robot.send_audio(SILENCE)
            with pytest.raises(RuntimeError, match="progress"):
                await robot.start_audio()
            device.answer = "ok"
        await asyncio.sleep(0)
        assert not audio and video == [key]
        assert device.operations == [0, 1, 1] and device.camera == ["query"]

    asyncio.run(trial())


def test_handshake_timeout_never_starts_camera_or_audio(session, monkeypatch):
    robot, device, audio, video = session
    device.answer = "offline"
    monkeypatch.setattr(voice_robot, "_HANDSHAKE_TIMEOUT", .03)

    async def trial():
        with pytest.raises(RuntimeError, match="authenticate"):
            async with robot:
                pytest.fail("missing owner session")
        assert not (audio or video or device.operations or device.camera)

    asyncio.run(trial())
