"""Offline owner-camera tests. FakeBeni and the viewer only exchange in-memory datagrams."""
import io
import json
import os
import sys

import pytest

from benibridge import h265, paired_runtime, server
from benibridge.robot_link.preview import PreviewLink


@pytest.fixture
def paired():
    pytest.importorskip("cryptography", minversion="44")
    from benibridge import paired
    return paired


@pytest.fixture
def transport(paired):
    if not paired_runtime.ROOT.exists():
        pytest.skip("optional pinned Beni is Alive transport not installed")
    # An installed but modified runtime must fail verification, not be skipped.
    core, _ = paired_runtime.load()
    return core


@pytest.fixture
def owner(tmp_path, paired):
    from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

    app, device = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    path = tmp_path / "owner.json"
    path.touch(mode=0o600)
    path.write_text(json.dumps({
        "identity_priv": app.private_bytes_raw().hex(),
        "device_pub": device.public_key().public_bytes_raw().hex(),
        "pair_id": os.urandom(16).hex(),
    }))
    return path, device, app.public_key().public_bytes_raw()


@pytest.fixture
def session(owner, paired, transport):
    path, device_key, app_public = owner
    identity = paired.load_pair(path)
    to_app, to_device, topics = [], [], []

    class Camera(transport.FakeBeni):
        def _sample(self, topic, payload):
            topics.append(topic)
            assert topic == transport.TOPIC_SEC_APP
            super()._sample(topic, payload)

    device = Camera(to_app.append, device_key, app_public, identity[1])
    viewer = paired.Viewer(to_device.append, identity, io.BytesIO())

    def exchange(*, closing=False):
        for _ in range(30):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                viewer.core.on_dgram(to_app.pop(0))
            if not closing:
                viewer.check()
        pytest.fail("simulated transport did not settle")

    viewer.check()
    viewer.core.start()
    yield viewer, exchange

    viewer.core.close()
    exchange(closing=True)
    assert topics == [transport.TOPIC_SEC_APP, transport.TOPIC_SEC_APP]
    assert not device.ucp.st.get("deliver_err")
    assert not viewer.core.ucp.st.get("rc_hb_tx")
    assert device.creds is None and device.prov is None


def test_authenticated_camera_only_emits_complete_hevc_after_ready(session, clip):
    viewer, exchange = session
    callback = viewer.core.ucp.on_media
    pictures = h265.access_units(h265.split_nals(clip.read_bytes()))
    key, is_key = next(pictures)
    delta, _ = next(pictures)
    assert is_key
    callback(1, key, 0)
    assert not viewer.output.getvalue()
    exchange()
    assert viewer.was_ready and viewer.core.state == "ready"
    assert viewer.core.ucp.connected
    callback(2, b"audio", 0)
    callback(0, b"message", 0)
    callback(1, key, None)
    callback(1, key[:200], viewer.more_bit)
    callback(2, b"audio", 0)
    assert not viewer.output.getvalue()
    callback(1, key[200:], 0)
    callback(1, delta, 0)
    assert viewer.output.getvalue() == b"".join(len(au).to_bytes(4, "big") + au for au in (key, delta))


def test_status_only_has_no_media_or_control_hook(owner, paired, transport):
    path, device_key, app_public = owner
    identity = paired.load_pair(path)
    with pytest.raises(ValueError):
        paired.Viewer(lambda _: None, identity, None, request_video=True)
    to_app, to_device, topics = [], [], []
    device = transport.FakeBeni(to_app.append, device_key, app_public, identity[1])
    sample = device._sample
    def record(topic, payload):
        topics.append(topic)
        sample(topic, payload)
    device._sample = record
    viewer = paired.Viewer(to_device.append, identity, None)
    def exchange():
        for _ in range(30):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                viewer.core.on_dgram(to_app.pop(0))
        pytest.fail("status link did not settle")
    viewer.core.start()
    exchange()
    viewer.check()
    assert viewer.was_ready and not getattr(viewer.core.ucp, "on_media", None)
    assert viewer.core.ucp.hb_payload is None
    viewer.core.ucp.ack()
    viewer.core.tick()
    exchange()
    viewer.check()
    viewer.close()
    exchange()
    assert topics == [transport.TOPIC_SEC_APP]*2
    assert not viewer.core.ucp.st.get("rc_hb_tx")


def test_no_business_or_control_messages_even_on_heartbeat(session):
    viewer, exchange = session
    exchange()
    assert viewer.core.state == "ready"
    with pytest.raises(RuntimeError, match="disabled"):
        viewer.core.request("forbidden", b"")
    with pytest.raises(RuntimeError, match="disabled"):
        viewer.core.put_plain("forbidden", b"")
    viewer.core.ucp.ack()
    viewer.core.tick()
    exchange()
    viewer.check()
    assert viewer.core.ucp.st["acks_tx"] > 0
    assert viewer.core.ucp.hb_payload is None
    assert not viewer.core.pending


@pytest.mark.parametrize("kind", ["payload", "counter"])
def test_unexpected_control_capability_fails_closed(session, kind):
    viewer, exchange = session
    exchange()
    if kind == "payload":
        viewer.core.ucp.hb_payload = lambda: pytest.fail("control hook was invoked")
    else:
        viewer.core.ucp.st["rc_hb_tx"] = 1
    with pytest.raises(RuntimeError, match="control"):
        viewer.check()
    viewer.core.ucp.hb_payload = None
    viewer.core.ucp.st.pop("rc_hb_tx", None)


def test_transport_leave_ends_viewer_even_if_session_state_still_ready(session, transport):
    viewer, exchange = session
    exchange()
    assert viewer.was_ready
    viewer.core.on_dgram(transport.UCP_LEAVE)
    assert not viewer.core.ucp.connected
    with pytest.raises(RuntimeError, match="Lost"):
        viewer.check()
    viewer.core.ucp.on_media(1, b"late video", 0)
    assert not viewer.output.getvalue()


def test_video_callback_failure_cannot_leave_a_healthy_session(session, transport):
    viewer, exchange = session
    exchange()
    viewer.output.close()
    endpoint = viewer.core.ucp
    # The reliable transport catches callback exceptions and counts dropped data.
    segment = transport.ucp_segment(b"frame", flags=transport.F_REL | (1 << 2),
                                    sn=endpoint.rcv_nxt, una=endpoint.snd_nxt)
    viewer.core.on_dgram(segment)
    assert endpoint.st["deliver_err"] == 1
    with pytest.raises(RuntimeError, match="Dropped"):
        viewer.check()


def test_missing_confirmation_times_out_without_output(owner, paired, transport):
    viewer = paired.Viewer(lambda _: None, paired.load_pair(owner[0]), io.BytesIO())
    viewer.core.start()
    viewer.started -= 9
    with pytest.raises(RuntimeError, match="authenticated"):
        viewer.check()
    assert not viewer.was_ready and not viewer.output.getvalue()


@pytest.mark.parametrize("permissions", [0o640, 0o604, 0o622])
def test_private_file_required(owner, paired, permissions):
    path = owner[0]
    path.chmod(permissions)
    with pytest.raises(ValueError, match="private"):
        paired.load_pair(path)


def test_wrong_owner_oversize_and_symlink_rejected(owner, paired, monkeypatch):
    path = owner[0]
    wrong_uid = os.geteuid() + 1
    with monkeypatch.context() as patch:
        patch.setattr(os, "geteuid", lambda: wrong_uid)
        with pytest.raises(ValueError, match="private"):
            paired.load_pair(path)
    link = path.with_suffix(".link")
    link.symlink_to(path)
    with pytest.raises(OSError):
        paired.load_pair(link)
    fifo = path.with_suffix(".fifo")
    os.mkfifo(fifo, 0o600)
    with pytest.raises(ValueError, match="private"):
        paired.load_pair(fifo)
    path.write_bytes(b" " * 32769)
    with pytest.raises(ValueError, match="private"):
        paired.load_pair(path)


@pytest.mark.parametrize("field", ["identity_priv", "device_pub", "pair_id"])
def test_bad_identity_rejected_without_echoing_contents(owner, paired, field):
    path = owner[0]
    values = json.loads(path.read_text())
    values[field] = "ab" * 15
    path.write_text(json.dumps(values))
    with pytest.raises(ValueError, match="Invalid") as error:
        paired.load_pair(path)
    assert all(secret not in str(error.value) for secret in values.values())


@pytest.mark.parametrize("address", ["127.0.0.1", "0.0.0.0", "203.0.113.1", "::1", "test.invalid"])
def test_paired_worker_rejects_invalid_target_before_credentials_or_socket(paired, monkeypatch, address):
    def forbidden(*args, **kwargs):
        pytest.fail("invalid address reached credential or socket handling")

    monkeypatch.setattr(paired, "load_pair", forbidden)
    monkeypatch.setattr(paired.socket, "socket", forbidden)
    monkeypatch.setenv("BENI_DEBUG_UCP", "1")
    with pytest.raises(ValueError):
        paired.run(address, None, io.BytesIO())
    assert "BENI_DEBUG_UCP" not in os.environ


def test_check_paired_preview_only_passes_selected_source(monkeypatch, tmp_path):
    path = tmp_path / "example owner.json"
    calls = []

    async def inspect(link):
        calls.append(link)

    monkeypatch.setattr(server, "check_preview", inspect)
    monkeypatch.setattr(server, "run", lambda *a, **kw: pytest.fail("server launch"))
    server.main(["--link", "paired", "--robot-ip", "192.168.1.2", "--pair-file", str(path), "--check-preview"])
    link, = calls
    assert isinstance(link, PreviewLink)
    assert not link.permits_motion() and not link.allows_action()
    assert link._command == [sys.executable, "-m", "benibridge.paired", "192.168.1.2", str(path)]
    server.main(["--link", "paired", "--robot-ip", "192.168.1.2", "--pair-file", str(path),
                 "--request-video", "--check-preview"])
    assert calls[-1]._command == link._command + ["--request-video"]
    assert not calls[-1].permits_motion() and not calls[-1].allows_action()


@pytest.mark.parametrize("options", [
    "--link paired --pair-file dummy --check-preview",
    "--link paired --robot-ip 192.168.1.2 --check-preview",
    "--link paired --robot-ip 192.168.1.2 --pair-file dummy",
    "--link paired --robot-ip 192.168.1.2 --pair-file dummy --headset-ip 192.168.1.2",
    "--link paired --robot-ip 127.0.0.1 --pair-file dummy --check-preview",
    "--link paired --robot-ip 203.0.113.8 --pair-file dummy --check-preview",
    "--link mock --pair-file dummy",
    "--link mock --request-video",
    "--link gateway --request-video --check-preview",
    "--link sdk --request-video --sdk-credentials dummy --check-preview",
    "--link gateway --robot-ip 192.168.1.2 --check-preview",
    "--link sdk --pair-file dummy --sdk-credentials dummy --check-preview",
    *[f"--link paired --robot-ip 192.168.1.2 --pair-file dummy --headset-ip 192.168.1.3 {option}"
      for option in ("--sdk-motion", "--sdk-aim-only", "--sdk-actions", "--sdk-credentials dummy")],
])
def test_invalid_or_mixed_pairing_exits_before_launch(monkeypatch, options):
    def forbidden(*args, **kwargs):
        pytest.fail("invalid configuration reached a device or listener")

    monkeypatch.setattr(server, "check_preview", forbidden)
    monkeypatch.setattr(server, "run", forbidden)
    with pytest.raises(SystemExit) as error:
        server.main(options.split())
    assert error.value.code


@pytest.fixture
def live_session(owner, paired, transport):
    pytest.importorskip("nebi")
    from nebi.catalog.registry import CATALOG

    path, device_key, app_public = owner
    identity = paired.load_pair(path)
    to_app, to_device, requests = [], [], []

    class Camera(transport.FakeBeni):
        ready, result = 0, 0

        def _sample(self, topic, payload):
            if topic == transport.TOPIC_SEC_APP:
                return super()._sample(topic, payload)
            kind, body = transport.env_parse(payload)
            assert kind == "sealed"
            plain = self.chan.open(body, topic=transport.aad_suffix(topic))
            assert topic in ("app/cmd/vt/status_req", "app/cmd/vt/set_mode_req", "app/cmd/vt/req_iframe")
            name = topic.removeprefix("app/cmd/vt/")
            msg = CATALOG.get_proto_class(topic.removeprefix("app")).FromString(plain)
            field = "mode" if name == "set_mode_req" else "version"
            assert msg.header.seq_num and msg.data.HasField(field)
            requests.append((name, getattr(msg.data, field)))
            if name == "req_iframe":
                return
            reply = topic.removeprefix("app").removesuffix("_req") + "_rsp"
            rsp = CATALOG.get_proto_class(reply)()
            rsp.header.seq_num = msg.header.seq_num
            if name == "status_req":
                rsp.data.ready = self.ready
            else:
                rsp.data.ret_code = self.result
            dest = "device" + reply
            self._put(dest, transport.env_sealed(self.chan.seal(
                rsp.SerializeToString(), topic=transport.aad_suffix(dest))))

    device = Camera(to_app.append, device_key, app_public, identity[1])
    viewer = paired.Viewer(to_device.append, identity, io.BytesIO(), request_video=True)

    def exchange(*, closing=False):
        for _ in range(30):
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                viewer.core.on_dgram(to_app.pop(0))
            if not closing:
                viewer.check()
            if not to_device and not to_app:
                return
        pytest.fail("camera did not settle")

    with pytest.raises(RuntimeError, match="permission"):
        viewer.core.live_video(True)
    viewer.core.start()
    yield viewer, exchange, device, requests
    assert not device.ucp.st.get("deliver_err")
    assert not viewer.core.ucp.st.get("rc_hb_tx")
    assert device.creds is None and device.prov is None


def test_live_session_starts_video_then_releases_it(live_session, clip):
    viewer, exchange, _, requests = live_session
    exchange()
    assert viewer.status == 0 and requests == [("status_req", 1)]
    viewer.auth_at -= 2
    exchange()
    assert viewer.start_result == 0
    assert requests[1:] == [("set_mode_req", 1), ("req_iframe", 1)]
    with pytest.raises(RuntimeError, match="disabled"):
        viewer.core.request("forbidden", b"")
    with pytest.raises(ValueError, match="preview"):
        viewer.core.live_video(2)
    key, _ = next(h265.access_units(h265.split_nals(clip.read_bytes())))
    viewer.receive(1, key[:200], viewer.more_bit)
    viewer.receive(1, key[200:], 0)
    viewer.last_refresh -= 2
    exchange()
    assert viewer.key_pictures == viewer.pictures == 1
    assert viewer.video_bytes == len(key)
    viewer.close()
    exchange(closing=True)
    assert requests[3:] == [("set_mode_req", 0)]


def test_existing_video_is_left_alone_and_refreshes_are_bounded(live_session):
    viewer, exchange, device, requests = live_session
    device.ready = 1
    exchange()
    viewer.receive(1, b"partial", viewer.more_bit)
    viewer.auth_at -= 2
    for _ in range(6):
        viewer.last_refresh -= 2
        exchange()
    viewer.close()
    exchange(closing=True)
    assert requests == [("status_req", 1)] + [("req_iframe", 1)] * 3


def test_declined_stream_never_retried_or_stopped(live_session):
    viewer, exchange, device, requests = live_session
    exchange()
    device.result = 1
    viewer.auth_at -= 2
    with pytest.raises(RuntimeError, match="declined"):
        exchange()
    viewer.close()
    exchange(closing=True)
    assert requests == [("status_req", 1), ("set_mode_req", 1)]
