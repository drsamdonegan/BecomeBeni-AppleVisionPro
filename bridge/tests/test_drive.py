"""Offline controls from the 50 Hz headset protocol to the standing word."""
import asyncio
from itertools import product
import math
from types import SimpleNamespace

import pytest

from benibridge import paired_runtime, server, wire
from benibridge.drive import standing_heartbeat
from benibridge.robot_link.drive_sim import DriveSimLink, PracticeRobot
from benibridge.safety import SafetyConfig, SafetyController


def test_standing_word_agrees_with_owner_codec_and_locks_non_motion_bits():
    if not paired_runtime.ROOT.exists():
        pytest.skip("Install the pinned owner codec to compare packets")
    _, media = paired_runtime.load()
    for throttle, yaw, rate, pitch in product((-300, 0, 300), (-600, 0, 600), (-180, 0, 180), (0, 31, 35, 62)):
        word = standing_heartbeat(throttle, yaw, pan_rate=rate, pitch_channel=pitch)
        assert word == media.RcHeartbeat(ch0=1000 + throttle, ch1=1000 + yaw,
                                         ch2=1000 + rate, ch3=pitch, nav_flag=1).pack()
        assert int.from_bytes(word, "little") >> 39 == 0x01020FBEFA1F43E8 >> 39


@pytest.mark.parametrize("axes", [(1001, 0, 0, 31), (0, -1001, 0, 31), (0, 0, 1001, 31),
                                  (0, 0, 0, 63), (0, 0, 0, -1), (True, 0, 0, 31), (0, 1.5, 0, 31)])
def test_refuse_out_of_range_and_noninteger_commands(axes):
    with pytest.raises(ValueError):
        standing_heartbeat(*axes[:2], pan_rate=axes[2], pitch_channel=axes[3])


def test_turn_and_travel_in_chassis_frame_even_with_full_opposite_look():
    for throttle, yaw in product((-300, 0, 300), (-600, 0, 600)):
        fixed, looking = PracticeRobot(), PracticeRobot()
        for i in range(51):
            fixed.update(i/50, throttle, yaw, 0, 0)
            looking.update(i/50, throttle, yaw, -1000, 800)
            assert fixed.view[:3] == looking.view[:3]
        assert fixed.heading == pytest.approx(math.radians(180) * yaw / 1000)
        assert looking.pan < 0 < looking.tilt
        if not throttle:
            assert (fixed.x, fixed.z) == (0, 0)
        elif not yaw:
            assert fixed.z == pytest.approx(throttle * .004)
            assert fixed.x == 0
        else:
            assert fixed.x * yaw * throttle > 0
            assert fixed.z * throttle > 0


def test_ramp_does_not_accelerate_on_repeat_ticks_and_brakes_before_reversal():
    safety = SafetyController(SafetyConfig(ramp_drive=True))
    def tick(seq, t=1000, y=-1000, held=True):
        control = wire.Control(seq, seq*20000, wire.FLAG_DEADMAN if held else 0,
                               throttle=t, yaw=y, head_pan=500, head_tilt=200)
        safety.on_control(control, seq/50, True)
        out = safety.output(seq/50)
        assert (out.head_pan, out.head_tilt) == (500, 200)
        return out.throttle, out.yaw

    assert tick(0, 0, 0, False) == (0, 0)
    for i in range(1, 11):
        assert tick(i) == (30*i, -60*i)
    assert tick(11, 100, -100) == (30, -60)
    assert tick(12) == (60, -120)
    assert safety.output(.26).throttle == 60
    assert safety.output(.28).throttle == 60
    assert tick(15) == (90, -180)
    for i in range(16, 21):
        assert tick(i, -1000, 1000) == (0, 0)
    assert tick(22, -1000, 1000) == (-30, 60)
    assert tick(23, 0, 0, False) == (0, 0)
    assert tick(24) == (0, 0)  # release does not bypass reversal dwell


def test_practice_has_no_robot_or_sdk_flags():
    for args in (["--pair-file", "profile"], ["--sdk-motion"], ["--sdk-credentials", "credentials"]):
        with pytest.raises(SystemExit) as error:
            server.main(["--link", "drive-sim", *args])
        assert error.value.code == 2


def test_release_cannot_be_skipped_when_a_second_press_arrives_in_the_same_tick():
    safety = SafetyController(SafetyConfig(ramp_drive=True))
    def send(i, held):
        packet = wire.Control(i, 1000*i, wire.FLAG_DEADMAN if held else 0, throttle=1000 if held else 0)
        safety.on_control(packet, i*.001, True)
    send(1, False)
    send(18, True)
    assert safety.output(.02).throttle == 30
    send(30, False)
    send(35, True)
    assert safety.output(.04).throttle == 0
    assert safety.output(.06).throttle == 0
    send(73, True)
    assert safety.output(.08).throttle == 30

