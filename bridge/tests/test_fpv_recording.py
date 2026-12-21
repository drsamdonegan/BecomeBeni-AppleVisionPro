"""FPV storage checks and private camera transactions with the pinned in-memory owner link."""
import os

import pytest

from benibridge.fpv_recording import CAMERA, STORAGE, REPLY, Recorder
from test_standing_nod import runtime  # noqa: F401
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey
from nebi.catalog.registry import CATALOG

REQUEST = "app/cmd/camera/record_req"
TRIGGER = "app/cmd/camera/unified_cmd"


def proto(topic):
    return CATALOG.get_proto_class(topic[topic.index("/"):])


class Camera:
    def __init__(self, runtime):
        from benibridge import standing_look as look, standing_nod as nod

        self.transport, media = runtime
        self.sent, self.to_app, self.to_robot = [], [], []
        app, robot = X25519PrivateKey.generate(), X25519PrivateKey.generate()
        pair = os.urandom(16)
        self.link = look.LookLink(self.to_robot.append, (app, pair, robot.public_key().public_bytes_raw()),
                                  nod.Watch(), self.transport, media, None, {}, lambda: 0)
        self.robot = self.transport.FakeBeni(self.to_app.append, robot, app.public_key().public_bytes_raw(), pair)
        self.rec = Recorder(self.link)
        assert not self.rec.request(True, 0.)
        self.exchange(0.)
        assert self.link.ready
        # FakeBeni normally only handles Wi-Fi requests. Decode the actual camera
        # protobufs at the other end of this authenticated in-memory session.
        self.robot._sample = self.command

    def command(self, topic, payload):
        assert topic in (TRIGGER, REQUEST)
        kind, body = self.transport.env_parse(payload)
        assert kind == "sealed"
        plain = self.robot.chan.open(body, topic=self.transport.aad_suffix(topic))
        self.sent.append((topic, proto(topic).FromString(plain)))

    def exchange(self, now):
        for _ in range(30):
            if not self.to_app and not self.to_robot:
                return
            while self.to_robot:
                self.robot.on_dgram(self.to_robot.pop(0))
            while self.to_app:
                self.link.receive(self.to_app.pop(0), now)
        pytest.fail("Transport did not settle")

    def publish(self, now, topic, seq=1, **values):
        msg = proto(topic)()
        msg.header.seq_num = seq
        for key, value in values.items():
            if value is not None:
                setattr(msg.data, key, value)
        sealed = self.robot.chan.seal(msg.SerializeToString(), topic=self.transport.aad_suffix(topic))
        self.robot._put(topic, self.transport.env_sealed(sealed))
        self.exchange(now)

    def camera(self, now, state=0, version=2, seconds=0):
        self.publish(now, CAMERA, record_response_version=version, recording_state=state,
                     rec_duration_s=seconds, rec_state=int(state == 1))

    def card(self, now, **fields):
        self.publish(now, STORAGE, **(dict(storage_type=1, sd_status=1) | fields))

    def respond(self, now, **fields):
        msg = next(msg for t, msg in reversed(self.sent) if t == REQUEST)
        self.publish(now, REPLY, **(dict(seq=msg.header.seq_num, request_id=msg.data.request_id,
                                        action=msg.data.action, ret_code=0, state=2) | fields))

    def begin(self, version=2):
        self.camera(0., version=version)
        self.card(0.)
        assert self.rec.update(.1) == ("ready", 0)
        assert self.rec.request(True, .1)
        self.exchange(.1)
        assert len(self.sent) == 1 and self.sent[0][0] == REQUEST
        msg = self.sent[0][1]
        assert msg.header.seq_num and msg.data.action == 1 and msg.data.request_id
        assert self.rec.update(.1) == ("starting", 0)


@pytest.fixture
def cam(runtime):  # noqa: F811
    c = Camera(runtime)
    yield c
    assert not c.link.sent
    assert not c.link.core.ucp.st.get("deliver_err")
    c.link.close()


@pytest.mark.parametrize("version", [1, 2])
def test_start_stop_in_place_and_confirm_only_from_camera_status(cam, version):
    r = cam.rec
    core = cam.link.core
    core.responses_raw[999] = "device/cmd/audio/op_rsp", b"voice"
    cam.begin(version)
    assert cam.link.watch.topics[CAMERA] == cam.link.watch.topics[STORAGE] == 1
    assert not r.request(True, .15) and not r.request(False, .15)
    cam.respond(.2)
    assert r.update(.2) == ("starting", 0)
    cam.camera(.3, 2, version, 7)
    assert r.update(.3) == ("starting", 0)
    cam.camera(.4, 1, version, 2)
    assert r.update(.4) == ("recording", 2)
    assert not r.request(True, .45)
    assert r.request(False, .5)
    cam.exchange(.5)
    assert cam.sent[-1][1].data.action == 2
    assert cam.sent[-1][1].data.request_id != cam.sent[0][1].data.request_id
    cam.respond(.6, state=0)
    assert r.update(.6) == ("stopping", 2)
    cam.camera(.7, 0, version)
    assert r.update(.7) == ("ready", 0)
    assert not r.request(False, .75)
    assert not core.pending and not core.responses
    assert core.responses_raw == {999: ("device/cmd/audio/op_rsp", b"voice")}
    if version == 2:
        assert [t for t, _ in cam.sent] == [REQUEST, REQUEST]
    else:
        assert [t for t, _ in cam.sent] == [REQUEST, TRIGGER, REQUEST, TRIGGER]
        for (_, msg), flag in zip(cam.sent[1::2], [2, 0]):
            assert not msg.HasField("header")
            assert len(msg.data.ListFields()) == 16
            assert msg.data.cmd_type == 2 and msg.data.trigger_flags == flag
            assert msg.data.ev_index == 9 and msg.data.zoom_data == 10
            assert msg.data.storage_type == msg.data.reserved == 0


@pytest.mark.parametrize("fields,reason", [
    (dict(sd_status=None), "unknown"), (dict(storage_type=None), "unknown"),
    (dict(sd_status=0), "missing"), (dict(sd_status=2), "unmounted"),
    (dict(storage_type=0), "internal"), (dict(sd_status=3), "storage"),
    (dict(sd_status=2, msd_active=1), "usb"), (dict(sd_threshold_alert=1), "full"),
    (dict(sd_total_space=1000, sd_used_space=24, recording_min_free_space_mb=1), "full"),
])
def test_no_start_without_available_selected_sd(cam, fields, reason):
    cam.camera(0.)
    cam.card(0., **fields)
    assert cam.rec.update(.1)[0] == reason
    assert not cam.rec.request(True, .1)
    assert not cam.sent


@pytest.mark.parametrize("version", [None, 0, 3])
def test_undeclared_version_never_guesses_a_trigger(cam, version):
    cam.camera(0., version=version)
    cam.card(0.)
    assert cam.rec.update(.1)[0] == "unsupported"
    assert not cam.rec.request(True, .1)


def test_observed_external_recording_and_error_after_start(cam):
    cam.camera(0., 1)
    cam.card(0., storage_type=0)
    assert cam.rec.update(.1)[0] == "other"
    assert not cam.rec.request(False, .1)
    cam.card(.2, sd_status=3)
    assert cam.rec.update(.2)[0] == "recording"
    assert cam.rec.request(False, .2)


def test_stale_or_unreadable_camera_and_storage(cam):
    cam.camera(0., 2, seconds=5)
    cam.card(0.)
    assert cam.rec.update(.1) == ("busy", 0)
    cam.camera(6.)
    assert not cam.rec.request(True, 6.)
    cam.card(6.)
    assert cam.rec.update(6.)[0] == "ready"
    cam.link.core.on_plain(CAMERA, b"\xff")
    assert not cam.rec.request(True, 6.1)
    cam.publish(6.2, CAMERA, rec_state=1, record_response_version=2)
    assert cam.rec.update(6.2)[0] == "recording"
    assert cam.rec.update(12.)[0] == "unknown"


@pytest.mark.parametrize("wrong", [dict(seq=999), dict(action=2), dict(request_id=1), dict(ret_code=None)])
def test_admission_requires_exact_request_and_fresh_status(cam, wrong):
    cam.begin(1)
    cam.respond(.2, **wrong)
    assert cam.rec.update(.2)[0] == "starting"
    cam.card(.3, storage_type=0)
    cam.respond(.4)
    assert cam.rec.update(.4)[0] == "internal"
    cam.exchange(.5)
    assert len(cam.sent) == 1


@pytest.mark.parametrize("reason", ["pause", "timeout", "closed"])
def test_no_delayed_legacy_trigger_or_automatic_reverse(cam, reason):
    cam.begin(1)
    now = 81. if reason == "timeout" else .3
    cam.camera(now, version=1)
    cam.card(now)
    cam.respond(now)
    if reason == "pause":
        cam.rec.interrupt()
    if reason == "closed":
        cam.link.closing = True
    cam.rec.update(now)
    cam.rec.update(now + 1.)
    cam.exchange(now + 1.)
    assert len(cam.sent) == 1


@pytest.mark.parametrize("fields,reason", [(dict(ret_code=12), "usb"), (dict(ret_code=10), "full"),
                                           (dict(ret_code=5), "failed"), (dict(state=1), "failed")])
def test_v2_decline_or_incomplete_reply_never_reports_recording(cam, fields, reason):
    cam.begin()
    cam.respond(.2, **fields)
    assert cam.rec.update(.2)[0] == reason
    cam.camera(3.)
    assert cam.rec.update(3.)[0] == "ready"
    assert len(cam.sent) == 1


def test_lagging_response_does_not_delay_observed_recording_or_repeat(cam):
    cam.begin()
    assert cam.rec.update(1.)[0] == "starting"
    cam.camera(1.1, state=1, seconds=1)
    assert cam.rec.update(1.2) == ("recording", 1)
    cam.respond(2.)
    assert cam.rec.update(2.) == ("recording", 1)
    assert not cam.rec.request(True, 2.1)
    assert not cam.link.core.responses_raw and not cam.link.core.responses
    assert len(cam.sent) == 1


def test_version_change_between_admission_and_trigger_cancels_start(cam):
    cam.begin(1)
    cam.camera(1., version=2)
    cam.respond(1.1)
    assert cam.rec.update(1.1)[0] == "unknown"
    cam.exchange(1.2)
    assert len(cam.sent) == 1


def test_command_failure_does_not_retry_or_break_link(cam, monkeypatch):
    cam.camera(0.)
    cam.card(0.)
    calls = []

    def dropped(*args):
        calls.append(args)
        raise OSError("link down")

    monkeypatch.setattr(cam.transport.AppCore, "request", dropped)
    assert not cam.rec.request(True, .1)
    assert cam.rec.update(.1) == ("failed", 0)
    cam.camera(3.)
    assert cam.rec.update(3.) == ("ready", 0)
    assert len(calls) == 1 and cam.link.ready
