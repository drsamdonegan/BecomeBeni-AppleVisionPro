"""Use the pinned owner transport with in-memory datagrams and no robot."""
import os

import pytest

from benibridge.fpv_horn import request_horn
from test_standing_nod import runtime  # noqa: F401


def test_native_horn_is_a_single_speaker_command_on_the_existing_owner_session(runtime):  # noqa: F811
    from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey
    from nebi.catalog.registry import CATALOG
    from benibridge import standing_look as look, standing_nod as nod

    transport, media = runtime
    to_app, to_robot, commands = [], [], []
    app, robot = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    identity = app, pair_id, robot.public_key().public_bytes_raw()
    link = look.LookLink(to_robot.append, identity, nod.Watch(), transport, media, None, {}, lambda: 0)
    device = transport.FakeBeni(to_app.append, robot, app.public_key().public_bytes_raw(), pair_id)
    link.core.on_tx = lambda topic, raw: commands.append((topic, raw))

    def exchange():
        for _ in range(30):
            if not to_robot and not to_app:
                return
            while to_robot:
                device.on_dgram(to_robot.pop(0))
            while to_app:
                link.receive(to_app.pop(0), 1.)
        pytest.fail("session did not settle")

    assert not request_horn(link)
    exchange()
    assert link.ready and not commands
    core = link.core
    core.responses_raw[1] = "device/cmd/speaker/play_rsp", b"old"
    core.responses_raw[2] = "device/cmd/audio/op_rsp", b"voice"
    core.responses.update(core.responses_raw)
    assert request_horn(link)
    exchange()
    assert len(commands) == 1
    topic, payload = commands[0]
    assert topic == "app/cmd/speaker/play_cmd"
    msg = CATALOG.get_proto_class("/cmd/speaker/play_cmd").FromString(payload)
    assert msg.header.seq_num and msg.header.seq_num not in core.pending
    assert msg.data.HasField("sound_effect_id") and msg.data.sound_effect_id == 0
    assert core.responses_raw == core.responses == {2: ("device/cmd/audio/op_rsp", b"voice")}
    assert not core.ucp.st.get("deliver_err") and not link.sent
    with pytest.raises(nod.Stop, match="Requests disabled"):
        core.request("/cmd/speaker/play", media.speaker_play_data(1), topic=topic)
    link.close()
    assert not request_horn(link) and len(commands) == 1


def test_horn_transport_error_does_not_retry_or_stop_fpv(runtime, monkeypatch):  # noqa: F811
    from types import SimpleNamespace

    transport, _ = runtime
    core = SimpleNamespace(responses_raw={})
    link = SimpleNamespace(core=core, ready=True, closing=False)
    attempts = []

    def disconnected(*args, **kwargs):
        attempts.append(args)
        raise OSError("link down")

    monkeypatch.setattr(transport.AppCore, "request", disconnected)
    assert not request_horn(link)
    assert len(attempts) == 1
