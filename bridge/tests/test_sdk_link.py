"""Exercise the SDK adapter process boundary using an encoded fixture and no robot."""
import asyncio
import json
import time
from pathlib import Path

import pytest

from benibridge import h265, wire
from benibridge.robot_link.sdk import SDKRobotLink


FIXTURE = Path(__file__).resolve().parents[2] / "fixtures/testsrc_640x480_30fps.h265"
HELPER = """#!/usr/bin/env python3
import json, pathlib, struct, sys, time
root = pathlib.Path(sys.argv[1]).parent
def record(k, b):
    sys.stdout.buffer.write(struct.pack('>cI', k, len(b)) + b)
    sys.stdout.buffer.flush()
motion = int(sys.argv[2])
actions = int(sys.argv[3])
record(b'S', bytes([motion, actions]))
stale = struct.pack('>Q', time.time_ns()//1_000_000 - 1000)
record(b'V', stale + (root/'frame.h265').read_bytes())
record(b'D', b'')
record(b'V', struct.pack('>Q', time.time_ns()//1_000_000) + (root/'frame.h265').read_bytes())
with (root/'commands').open('w') as log:
    for line in sys.stdin:
        log.write(line)
"""


def test_sdk_independent_video_keeps_timestamps_and_has_no_drive(tmp_path):
    pytest.importorskip("av")
    helper = tmp_path / "helper"
    helper.write_text(HELPER)
    helper.chmod(0o700)
    credentials = tmp_path / "test.json"
    credentials.write_text("{}")
    au, _ = next(h265.access_units(h265.split_nals(FIXTURE.read_bytes())))
    (tmp_path / "frame.h265").write_bytes(au)
    link = SDKRobotLink(str(helper), credentials, False, False, 0, 0, independent_video=True)

    async def exercise():
        await link.connect()
        frames = link.video_frames()
        try:
            frame = await asyncio.wait_for(anext(frames), 3)
            assert frame.keyframe and h265.is_keyframe(frame.data)
            assert frame.data != au and (frame.width, frame.height) == (512, 384)
            assert frame.bridge_rx_us % 1000 == 0 and frame.bridge_rx_us > 0
            assert not link.permits_motion() and not link.allows_action()
        finally:
            await frames.aclose()
            await link.close()
    asyncio.run(exercise())


@pytest.mark.parametrize("motion", [False, True])
def test_sdk_pipe_video_timestamp_motion_gate_and_single_action(tmp_path, motion):
    helper = tmp_path / "helper"
    helper.write_text(HELPER)
    helper.chmod(0o700)
    credentials = tmp_path / "test.json"
    credentials.write_text("{}")
    encoded, key = next(h265.access_units(h265.split_nals(FIXTURE.read_bytes())))
    assert key
    (tmp_path / "frame.h265").write_bytes(encoded)
    link = SDKRobotLink(str(helper), credentials, motion, motion, 0, 0, start_pitch_channel=23)

    async def check():
        await link.connect()
        try:
            video = link.video_frames()
            pic = await asyncio.wait_for(anext(video), 2)
            assert pic.data == encoded and pic.keyframe
            assert 0 <= time.time_ns() // 1000 - pic.bridge_rx_us < 500_000
            assert link.is_ready() is motion
            assert link.state() == (wire.LINK_READY if motion else wire.LINK_PREVIEW)
            link.send_sticks(0, 0, 25, 40)
            if motion:
                link.send_action(wire.ACTION_FLIP_LEFT)
                link.send_sticks(0, 0, 25, 40)
            else:
                with pytest.raises(RuntimeError):
                    link.send_action(wire.ACTION_FLIP_LEFT)
        finally:
            await link.close()
        assert link.state() == wire.LINK_DISCONNECTED

    asyncio.run(check())
    records = [json.loads(line) for line in (tmp_path / "commands").read_text().splitlines()]
    sticks = [r for r in records if r["kind"] == "sticks"]
    assert [r["action"] for r in sticks] == ([0, wire.ACTION_FLIP_LEFT, 0] if motion else [])
    assert any(r["kind"] == "keyframe" for r in records)


def test_separate_sdk_parameter_sets_are_prepended_to_random_access_picture():
    link = SDKRobotLink("unused", FIXTURE, False, False, 0, 0)
    first, _ = next(h265.access_units(h265.split_nals(FIXTURE.read_bytes())))
    raw_nals = h265.split_nals(first)
    configs = [n for n in raw_nals if h265.nal_type(n) in (32, 33, 34)]
    vcl = b"".join(b"\0\0\0\1" + n for n in raw_nals if h265.is_vcl(h265.nal_type(n)))
    assert link._with_parameter_sets(vcl) == (vcl, False)
    for nal in configs:
        assert link._with_parameter_sets(b"\0\0\0\1" + nal) == (b"", False)
    frame, key = link._with_parameter_sets(vcl)
    assert key and h265.is_keyframe(frame)


@pytest.mark.parametrize("motion", [False, True])
def test_camera_mode_helper_receives_only_explicit_motion_enabled_requests(tmp_path, motion):
    helper = tmp_path / "helper"
    helper.write_text(HELPER.replace("bytes([motion, actions])", "bytes([0, 0, 2])"))
    helper.chmod(0o700)
    credentials = tmp_path / "test.json"
    credentials.write_text("{}")
    frame, _ = next(h265.access_units(h265.split_nals(FIXTURE.read_bytes())))
    (tmp_path / "frame.h265").write_bytes(frame)
    link = SDKRobotLink(str(helper), credentials, motion, False, 0, 0, pitch_range_deg=[-25, 30])

    async def check():
        await link.connect()
        try:
            link.request_manual_camera()
            link.request_manual_camera()
            assert not link.is_ready()
        finally:
            await link.close()
        assert link.camera_mode() == wire.CAMERA_UNKNOWN

    asyncio.run(check())
    commands = [json.loads(line) for line in (tmp_path / "commands").read_text().splitlines()]
    requests = [command for command in commands if command["kind"] == "manualcamera"]
    assert len(requests) == int(motion)


def test_sdk_fails_cleanly_before_a_session_is_ready(tmp_path):
    helper = tmp_path / "exits"
    helper.write_text("#!/bin/sh\nexit 1\n")
    helper.chmod(0o700)
    link = SDKRobotLink(str(helper), FIXTURE, False, False, 0, 0)
    with pytest.raises(RuntimeError, match="SDK client exited"):
        asyncio.run(link.connect())
    assert link.state() == wire.LINK_DISCONNECTED
