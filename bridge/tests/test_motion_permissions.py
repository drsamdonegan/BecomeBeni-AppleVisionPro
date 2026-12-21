"""Operator permissions and watchdogs exercised offline, including malformed wire input."""
import asyncio
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from benibridge import server, wire
from benibridge.robot_link.mock import MockRobotLink
from benibridge.robot_link.sdk import SDKRobotLink
from benibridge.safety import SafetyConfig, SafetyController


PEER = ("127.0.0.1", 4242)
DEADMAN = wire.FLAG_DEADMAN
INHIBIT = wire.FLAG_INHIBIT_HEAD
MODE = wire.FLAG_CAMERA_MODE_STATUS
REQUEST = MODE | wire.FLAG_REQUEST_MANUAL_CAMERA


@pytest.fixture
def bridge(clip, monkeypatch):
    link = MockRobotLink(clip)
    link._state = wire.LINK_READY
    instance = server.Bridge(link, SafetyController())
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(server, "time", SimpleNamespace(monotonic=lambda: clock.now))
    return instance, clock


def send(bridge, seq, flags=0, *, age=0, **kwargs):
    instance, clock = bridge
    clock.now = seq / 50 + age
    pkt = wire.Control(seq, 27_000_000 + seq * 20_000, flags, **kwargs)
    instance.datagram_received(pkt.encode(), PEER)
    instance._stick_tick()


@pytest.mark.parametrize("state", [wire.LINK_PREVIEW, wire.LINK_READY, wire.LINK_AIM_ONLY])
def test_preview_requires_explicit_capability_even_if_adapter_reports_ready(bridge, state, monkeypatch):
    b, clock = bridge
    link = b.link
    link._state = state
    link.permits_motion = lambda: False
    link.is_ready = link.allows_action = lambda: True
    link.camera_mode = lambda: wire.CAMERA_SWITCH_AVAILABLE
    link.request_manual_camera = Mock()
    link.stop = Mock()
    for i in range(30):
        send(bridge, i, MODE)
    send(bridge, 30, DEADMAN | wire.FLAG_ARMED, action_code=wire.ACTION_JUMP, action_id=1)
    send(bridge, 31, DEADMAN, throttle=1000, head_pan=500)
    send(bridge, 32, MODE)
    send(bridge, 33, REQUEST)
    clock.now += 1
    b._stick_tick()

    async def failed_start():
        # Even the error path in run() must not send a neutral command to a viewer.
        link.connect = AsyncMock()
        monkeypatch.setattr(asyncio.get_running_loop(), "create_datagram_endpoint",
                            AsyncMock(side_effect=OSError("no socket")))
        with pytest.raises(OSError, match="no socket"):
            await server.run(link, b.safety, host="127.0.0.1", advertise=False)

    assert server._control_state(link) == wire.LINK_PREVIEW
    asyncio.run(failed_start())
    assert not link.stick_log and not link.action_log
    link.request_manual_camera.assert_not_called()
    link.stop.assert_not_called()


def test_aim_permission_passes_only_fresh_pan_tilt(bridge):
    b, _ = bridge
    b.link._state = wire.LINK_AIM_ONLY
    b.link.is_ready = lambda: True
    for i in range(30):
        send(bridge, i, head_pan=100)
    send(bridge, 30, DEADMAN | wire.FLAG_ARMED, action_id=1, action_code=wire.ACTION_JUMP)
    assert b.safety.last_action_result == wire.RESULT_REFUSED_LINK
    send(bridge, 31, DEADMAN, throttle=1000, yaw=800, head_pan=-380, head_tilt=100)
    assert b.link.stick_log[-1][1:] == (0, 0, -380, 100)
    assert not b.link.action_log and b.safety.state != wire.SAFETY_DRIVING
    send(bridge, 32, INHIBIT, head_pan=400)
    assert b.link.stick_log[-1][1:] == (0, 0, 0, 0)


def test_pose_fault_disarms_every_axis_and_requires_release(bridge):
    b, _ = bridge
    send(bridge, 0)
    send(bridge, 1, DEADMAN, throttle=500, head_pan=500, head_tilt=300)
    assert b.link.stick_log[-1][1:] == (150, 0, 500, 300)
    send(bridge, 2, INHIBIT | DEADMAN | wire.FLAG_ARMED, throttle=1000, head_pan=400,
         action_code=wire.ACTION_JUMP, action_id=1)
    send(bridge, 3, INHIBIT)
    send(bridge, 4, DEADMAN, throttle=1000, head_pan=500)
    assert all(not any(row[1:]) for row in b.link.stick_log[-3:])
    assert not b.link.action_log
    send(bridge, 5, head_pan=200)
    assert b.link.stick_log[-1][1:] == (0, 0, 200, 0)
    send(bridge, 6, DEADMAN, throttle=1000)
    assert b.link.stick_log[-1][1] == 300


def test_no_camera_switch_from_inhibited_packet(bridge):
    b, _ = bridge
    b.link._state = wire.LINK_PREVIEW
    send(bridge, 0, MODE | INHIBIT)
    send(bridge, 1, REQUEST | INHIBIT)
    assert b.link.camera_mode() == wire.CAMERA_SWITCH_AVAILABLE
    send(bridge, 2, MODE | INHIBIT)
    send(bridge, 3, REQUEST)
    assert b.link.camera_mode() == wire.CAMERA_MANUAL


def test_queued_packet_spends_existing_watchdog_budget(bridge):
    b, clock = bridge
    send(bridge, 0)
    send(bridge, 1, DEADMAN, throttle=500, head_pan=800, age=.11)
    assert b.link.stick_log[-1][1:] == (150, 0, 800, 0)
    clock.now += .05  # 160 ms since send, only 50 ms since receipt.
    b._stick_tick()
    assert b.safety.state == wire.SAFETY_WATCHDOG
    assert b.link.stick_log[-1][1:] == (0, 0, 0, 0)
    send(bridge, 10, DEADMAN, throttle=500, head_pan=800)
    assert b.link.stick_log[-1][1:] == (0, 0, 0, 0)


@pytest.mark.parametrize("fault", ["truncated", "axis", "flags", "action"])
def test_corrupt_control_revokes_only_its_own_session(bridge, fault):
    b, _ = bridge
    send(bridge, 0)
    send(bridge, 1, DEADMAN, throttle=500, head_pan=800)
    data = bytearray(wire.Control(2, 27_040_000, DEADMAN, throttle=1000).encode())
    if fault == "truncated":
        data.pop()
    elif fault == "axis":
        data[20:22] = (1001).to_bytes(2, "little")
    elif fault == "flags":
        data[16] |= 0x80
    else:
        data[17] = 99
    b.datagram_received(bytes(data), ("127.0.0.1", 4243))
    b._stick_tick()
    assert b.link.stick_log[-1][1] == 150
    b.datagram_received(bytes(data), PEER)
    b._stick_tick()
    assert b.safety.last_seq == 1
    assert b.link.stick_log[-1][1:] == (0, 0, 0, 0)
    send(bridge, 3, DEADMAN, throttle=500)
    assert b.link.stick_log[-1][1] == 0


def test_sdk_fault_cancels_aim_instead_of_commanding_center(clip):
    link = SDKRobotLink("unused", clip, True, False, 10, 0, start_pitch_channel=20)
    link.is_ready = lambda: True
    link._write = Mock(side_effect=[True, False, True])
    link.send_sticks(200, 0, 450, -150)
    link._last_axes = None  # Telemetry loss independently invalidates the cached sample.
    link.stop()  # Busy pipe.
    link.send_sticks(300, 0, 420, -130)  # A new target must not bypass a blocked stop.
    link.stop()  # Already stopped.
    assert [call.args[0]["kind"] for call in link._write.call_args_list] == ["sticks", "stop", "stop"]
    assert link._last_axes is None


def test_sdk_close_after_write_error_still_attempts_stop(clip):
    link = SDKRobotLink("unused", clip, True, False, 10, 0, start_pitch_channel=20)
    link.is_ready = lambda: True
    link._write = Mock(side_effect=[BrokenPipeError(), True])
    with pytest.raises(BrokenPipeError):
        link.send_sticks(200, 0, 450, -150)
    link.is_ready = lambda: False
    asyncio.run(link.close())
    assert link._write.call_args.args == ({"kind": "stop"},)


@pytest.mark.parametrize("state", [wire.LINK_PREVIEW, wire.LINK_AIM_ONLY, wire.LINK_READY])
def test_sdk_adapter_restricts_helper_to_operator_permissions(tmp_path, state):
    # Deliberately advertise full movement and stunt capabilities in every mode.
    helper = tmp_path / "helper"
    helper.write_text("""#!/usr/bin/env python3
import json, pathlib, struct, sys
sys.stdout.buffer.write(struct.pack('>cIBBB', b'S', 3, 1, 1, 4))
sys.stdout.buffer.flush()
commands = [json.loads(line) for line in sys.stdin]
pathlib.Path(sys.argv[1]).with_suffix('.log').write_text(json.dumps([sys.argv[2:], commands]))
""")
    helper.chmod(0o700)
    credentials = tmp_path / "test.json"
    credentials.write_text("{}")
    sdk = SDKRobotLink(str(helper), credentials, state == wire.LINK_READY, False,
                       10, 0, start_pitch_channel=20, aim_only=state == wire.LINK_AIM_ONLY)

    async def run():
        try:
            await sdk.connect()
            assert server._control_state(sdk) == state
            assert not sdk.allows_action()
            sdk.send_sticks(650, -810, 500, -250)
            with pytest.raises(RuntimeError):
                sdk.send_action(wire.ACTION_JUMP)
        finally:
            await sdk.close()

    asyncio.run(run())
    args, commands = json.loads(credentials.with_suffix(".log").read_text())
    assert ("--require-stop-v1" in args) == (state != wire.LINK_PREVIEW)
    assert ("--aim-only" in args) == (state == wire.LINK_AIM_ONLY)
    assert ("--require-aim-feedback-v1" in args) == (state == wire.LINK_AIM_ONLY)
    assert ("--require-drive-feedback-v1" in args) == (state == wire.LINK_READY)
    if state == wire.LINK_PREVIEW:
        assert commands == []
    else:
        assert [command["kind"] for command in commands] == ["sticks", "stop"]
        expected_drive = [650, -810] if state == wire.LINK_READY else [0, 0]
        assert commands[0]["axes"] == [*expected_drive, 500, -250]
        assert commands[0]["action"] == 0


@pytest.mark.parametrize("override", [
    {"motion": True}, {"actions": True}, {"pan_limit_deg": 0}, {"start_pitch_channel": None},
])
def test_aim_mode_requires_isolated_permission_and_calibration(clip, override):
    options = dict(motion=False, actions=False, pan_limit_deg=10, pan_zero_deg=0,
                   start_pitch_channel=24, aim_only=True)
    with pytest.raises(ValueError):
        SDKRobotLink("unused", clip, **(options | override))


@pytest.mark.parametrize("address", ["10.10.0.7", "::ffff:10.10.0.7"])
def test_only_allowed_headset_can_claim_video_or_submit_controls(clip, address):
    link = MockRobotLink(clip)
    link._state = wire.LINK_READY
    b = server.Bridge(link, SafetyController(), headset_ip="10.10.0.7")
    allowed = (address, 4242)
    unknown = ("10.10.0.8", 4242)
    hello = wire.Control(1, 1_000).encode()
    b.datagram_received(hello, unknown)
    b.datagram_received(hello, PEER)
    assert b.client is None
    b.datagram_received(hello, allowed)
    assert b.client == allowed
    b.datagram_received(wire.Control(2, 5_000, DEADMAN, throttle=500).encode(), unknown)
    assert b.safety.last_seq == 1 and b.stats["control_rx"] == 1
    b._client_seen -= server.CLIENT_TIMEOUT_S + 1
    b.datagram_received(hello, unknown)
    assert b.client == allowed


@pytest.mark.parametrize("host", ["::1", "127.0.0.1", "::ffff:127.0.0.1"])
def test_headset_pin_allows_local_flash_but_never_local_control(clip, host):
    b = server.Bridge(MockRobotLink(clip), SafetyController(), headset_ip="10.10.0.7")
    b.datagram_received(wire.encode_flash(12345), (host, 47801))
    b.datagram_received(wire.encode_flash(99999), ("10.10.0.7", 47802))
    b.datagram_received(wire.Control(1, 123).encode(), (host, 47801))
    assert b._flash_us == 12345 and b.client is None


@pytest.mark.parametrize("link", ["capture", "gateway", "sdk"])
def test_live_cli_requires_a_headset_pin_before_starting_a_session(link, monkeypatch):
    monkeypatch.setattr(server, "run", Mock(side_effect=AssertionError("unexpected listener")))
    args = ["--link", link]
    if link == "sdk":
        args += ["--sdk-credentials", "unused"]
    with pytest.raises(SystemExit, match="headset-ip"):
        server.main(args)


@pytest.mark.parametrize("parameter", ["watchdog_s", "speed_cap", "yaw_cap", "action_settle_s"])
def test_nonfinite_safety_limits_are_never_treated_as_full_scale(parameter):
    with pytest.raises(ValueError):
        SafetyConfig(**{parameter: float("nan")})


def test_wheel_commands_also_need_known_initial_pitch(clip):
    with pytest.raises(ValueError, match="pitch"):
        SDKRobotLink("unused", clip, True, False, 10, 0)


@pytest.mark.parametrize("state", [wire.LINK_READY, wire.LINK_AIM_ONLY])
def test_legacy_client_only_sees_preview_on_real_links(bridge, state, clip):
    b, _ = bridge
    sdk = SDKRobotLink("unused", clip, state == wire.LINK_READY, False, 10, 0,
                        start_pitch_channel=20, aim_only=state == wire.LINK_AIM_ONLY)
    b.link = sdk
    sdk.state = lambda: state
    sdk.camera_mode = lambda: wire.CAMERA_SWITCH_AVAILABLE
    sdk.request_manual_camera = Mock()
    sdk._write = Mock(return_value=True)
    send(bridge, 1, MODE, head_pan=1000)
    send(bridge, 2, REQUEST)
    send(bridge, 3, MODE)
    send(bridge, 4, DEADMAN, throttle=300, head_pan=30)
    assert b._peer_state() == wire.LINK_PREVIEW
    sdk._write.assert_not_called()
    sdk.request_manual_camera.assert_not_called()
    send(bridge, 5, MODE | wire.FLAG_POSE_GATE, head_pan=450)
    assert b._peer_state() == state
    assert sdk._write.call_args.args[0]["axes"] == [0, 0, 450, 0]
    send(bridge, 6, MODE, head_pan=1000)
    assert b._peer_state() == wire.LINK_PREVIEW
    assert sdk._write.call_args.args == ({"kind": "stop"},)
