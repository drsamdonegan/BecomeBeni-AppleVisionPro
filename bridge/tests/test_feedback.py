import math

import pytest

from benibridge.feedback import BATCH, Feedback, MODE, POWER, ROBOT

pytest.importorskip("nebi")


def sample(f, topic, at, **fields):
    msg = f.types[topic]()
    for key, value in fields.items():
        setattr(msg.data, key, value)
    f.observe(topic, msg.SerializeToString(), at)


def batch(f, seq, ts, mask=127, yaw=0.0, speed=0.0):
    msg = f.types[BATCH]()
    msg.data.version = 1
    msg.data.batch_seq = seq
    joint = msg.data.joints.add()
    joint.sample_ts_ns = ts
    joint.online_mask = mask
    joint.position.extend([0.0]*6 + [yaw])
    joint.velocity.extend([0.0]*5 + [speed, 0.0])
    return msg.SerializeToString()


def good(f):
    sample(f, ROBOT, 1, robot_state=3, velocity=0, abnormal_flags=0, gimbal_angle=-337)
    sample(f, POWER, 1, soc=73, abnormal_flags=0, power_bits=0)
    sample(f, MODE, 1, current_mode=1, sub_mode=0, is_locked=0, is_paused=0, ego_active=0,
           sub_mode_state=bytes(14))
    f.observe(BATCH, batch(f, 1, 500, yaw=math.pi/6), 1)


def test_owner_status_never_substitutes_candidate_yaw_for_joint_feedback():
    f = Feedback()
    sample(f, ROBOT, 1, robot_state=0, velocity=0, pitch_angle=-11, gimbal_angle=-337, abnormal_flags=0)
    sample(f, POWER, 1, soc=73, abnormal_flags=0, power_bits=1)
    sample(f, MODE, 1, current_mode=1, sub_mode=0, is_locked=1, is_paused=0, ego_active=0)
    f.observe("device/status/wifi/status", b"personal data", 1)
    result = "\n".join(f.report(1.09))
    assert "personal data" not in result and "yaw_deg" not in result
    assert "-33.70" in result and "Yaw encoder and wheel" in result
    assert "Candidate yaw from body tag 6=-33.7 degrees" in result
    assert "Robot inactive" in result and "Posture locked" in result and "External power" in result


def test_candidate_yaw_freshness_is_independent_of_other_body_fields():
    f = Feedback()
    sample(f, ROBOT, 1, gimbal_angle=-337)
    sample(f, ROBOT, 1.1, velocity=0)
    assert "tag 6=unknown" in " ".join(f.report(1.12))
    sample(f, ROBOT, 1.27, gimbal_angle=25)
    assert "tag 6=2.5 degrees samples=2 max_gap_ms=270" in " ".join(f.report(1.28))
    assert "tag 6=unknown" in " ".join(f.report(1.55))
    sample(f, ROBOT, 1.6, gimbal_angle=32768)
    assert f.rejected[ROBOT] == 1 and f.yaw_count == 2
    assert "tag 6=unknown" in " ".join(f.report(1.61))


def test_manual_reports_distinguish_independent_automatic_and_unsupported_layouts():
    f = Feedback()
    for state in [bytes([0, 1, 1, 2, 0x87]) + bytes(9), bytes([1]) + bytes(13),
                  bytes(5) + bytes([1]) + bytes(8), bytes(4) + bytes([8]) + bytes(9), bytes()]:
        sample(f, MODE, 1, current_mode=1, sub_mode=0, sub_mode_state=state)
    assert "separate=1 chassis follows camera=1 unknown=3" in " ".join(f.report(1.1))
    assert "Chassis steering unconfirmed." in list(f.blockers(1.1))


@pytest.mark.parametrize("seq,ts,mask,yaw", [
    (1, 501, 127, 0), (2, 500, 127, 0), (2, 501, 36, 0), (2, 501, 127, math.nan)])
def test_stale_partial_and_implausible_joint_samples(seq, ts, mask, yaw):
    f = Feedback()
    good(f)
    assert not list(f.blockers(1.01)) and f.latest[BATCH][1]["yaw_deg"] == 30
    assert list(f.blockers(1.13))
    f.observe(BATCH, batch(f, seq, ts, mask, yaw), 1.02)
    assert BATCH not in f.latest and f.rejected[BATCH] == 1


@pytest.mark.parametrize("state", [b"", bytes(13), bytes([1])+bytes(13), bytes(13)+bytes([1])])
def test_chassis_follow_and_unknown_manual_layout_block_aim(state):
    f = Feedback()
    good(f)
    sample(f, MODE, 1.01, current_mode=1, sub_mode=0, is_locked=0, is_paused=0, ego_active=0,
           sub_mode_state=state)
    assert "Chassis steering unconfirmed." in list(f.blockers(1.02))
    f.observe(BATCH, batch(f, 2, 501, speed=.30001), 1.03)
    assert "Wheels moving." in list(f.blockers(1.04))


def test_corrupt_telemetry_does_not_restore_previous_state():
    f = Feedback()
    good(f)
    f.observe(ROBOT, b"\xff", 1.02)
    assert ROBOT not in f.latest and f.rejected[ROBOT] == 1
    f.observe(BATCH, batch(f, 2, 501, speed=1.0), 1.03)
    assert "Wheels moving." in list(f.blockers(1.04))
    sample(f, MODE, 1.05, current_mode=1)
    assert "Manual camera mode unconfirmed." in list(f.blockers(1.06))
    assert len(list(f.blockers(5))) == 4


def test_two_encoder_samples_preserve_order_wheel_peak_and_sequence_gaps():
    f = Feedback()
    good(f)
    message = f.types[BATCH].FromString(batch(f, 3, 510, speed=-1.))
    message.data.joints.add().CopyFrom(f.types[BATCH].FromString(batch(f, 3, 530, yaw=.7)).data.joints[0])
    f.observe(BATCH, message.SerializeToString(), 1.05)
    assert [row[0] for row in f.joint_samples] == [510, 530]
    assert f.joint_count == 3 and f.joint_missing_packets == 1 and f.joint_max_gap_ns == 20
    assert "Wheels moving." in list(f.blockers(1.05))
    assert f.latest[BATCH][1]["yaw_deg"] == pytest.approx(math.degrees(.7), abs=.01)
    message.data.batch_seq = 4
    message.data.joints[0].sample_ts_ns = 529
    message.data.joints[1].sample_ts_ns = 550
    f.observe(BATCH, message.SerializeToString(), 1.1)
    assert BATCH not in f.latest and f.joint_samples == ()
    assert f.last_seq == 3 and f.last_joint_ts == 530 and f.joint_count == 3
