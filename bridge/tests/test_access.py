import json
import os

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from benibridge import check_access as a


def picture(i, nal=b"\x26\x01\x80"):
    raw = b"\0\0\0\1" + nal
    i.write(len(raw).to_bytes(4, "big"))
    i.write(raw)
    i.flush()


def status(i, topic, now=1.0, **changes):
    msg = i.feedback.types[topic]()
    fields = dict(a.EXPECTED[topic])
    fields.update(changes)
    if topic == a.MODE:
        fields["sub_mode_state"] = bytes([fields.pop("manual_state_byte0")]) + bytes(13)
    for key, val in fields.items():
        setattr(msg.data, key, val)
    i.observe(topic, msg.SerializeToString(), now)


def complete():
    i = a.Inventory()
    picture(i)
    status(i, a.ROBOT)
    status(i, a.MODE)
    return i


def test_missing_rejected_and_other_topic_are_distinct_and_private():
    i = complete()
    i.observe("device/unknown/imu/PRIVATE", b"SECRET", 1.0)
    report = i.report(1.1, True)
    assert report["complete"] and report["joint_state"] == "absent"
    assert report["received"]["other_sensor_name"] == 1
    assert "PRIVATE" not in json.dumps(report) and "SECRET" not in json.dumps(report)
    assert not i.report(2, True)["complete"]
    i.observe(a.BATCH, b"\xff", 1.)
    report = i.report(1.1, True)
    assert report["joint_state"] == "rejected" and report["rejected"]["sdk_batch"] == 1
    assert report["sensors"]["unreadable_or_unknown_version"] == 1
    assert not report["motion_authorized"]


def test_imu_only_data_never_counts_as_joint_readings():
    i = complete()
    m = i.feedback.types[a.BATCH]()
    m.data.version = m.data.batch_seq = 1
    imu = m.data.gimbal_imu.add(sample_ts_ns=2, online=1)
    for v in (imu.gyro, imu.accel, imu.euler):
        v.extend([0., 1., 2.])
    for _ in range(2):
        i.observe(a.BATCH, m.SerializeToString(), 1.0)
    report = i.report(1.04, True)
    assert report["sensors"] == {"without_joints": 2, "gimbal_imu_advancing": 1, "gimbal_imu_invalid": 1}
    assert report["joint_samples"] == 0
    assert report["joint_state"] == "rejected"


def test_valid_joints_are_a_lead_only_and_gaps_and_moving_wheels_block():
    i = complete()
    m = i.feedback.types[a.BATCH]()
    m.data.version = m.data.batch_seq = 1
    j = m.data.joints.add(sample_ts_ns=1, online_mask=127)
    j.position.extend([0.] * 7)
    j.velocity.extend([0.] * 7)
    i.observe(a.BATCH, m.SerializeToString(), 1.)
    r = i.report(1.01, True)
    assert r["complete"] and r["joint_state"] == "samples observed"
    assert not any(r[k] for k in ("motion_authorized", "pan_command_verified",
                                  "independent_stop_verified", "main_exposure_verified"))
    assert "gaps" in i.report(1.13, True)["joint_state"]
    m.data.batch_seq = 3
    j.sample_ts_ns = 100_000_001
    j.velocity[2] = -2.
    i.observe(a.BATCH, m.SerializeToString(), 1.1)
    r = i.report(1.12, True)
    assert not r["complete"] and r["missing_batches"] == 1 and "Wheel" in r["failure"]


@pytest.mark.parametrize("topic,field", [(a.ROBOT, "velocity"), (a.MODE, "manual_state_byte0")])
def test_contradictory_status_is_latched(topic, field):
    i = complete()
    status(i, topic, **{field: 1})
    status(i, topic)
    assert not i.report(1.1, True)["complete"]


def test_stream_ranges_ignore_non_camera_fields_and_do_not_establish_exposure():
    i = complete()
    for fps in (60, 30):
        m = i.stream_types[a.PERF]()
        m.data.fps = fps
        m.data.video_delay = 93
        i.observe(a.PERF, m.SerializeToString(), 1.0)
    i.observe(a.CAMERA, b"\xff", 1.0)
    report = i.report(1.1, True)
    assert report["video_field_ranges_raw"] == {"fps": (30, 60), "video_delay": (93, 93)}
    assert report["streams"]["camera_unreadable"] == 1
    assert not report["main_exposure_verified"]


def test_sei_counting_never_claims_main_camera_timing():
    i = complete()
    picture(i, b"\x4e\1\5\x32MDSTEREOPAIRV1\0\1" + bytes([1])*34 + b"\x80")
    picture(i, b"\x50\1\1\1\7\5\6SECRET\x80")
    picture(i, b"\x4e\1\5\xff")
    report = i.report(1.1, True)
    assert report["sei"] == dict(stereo_marker=1, picture_timing=1, unregistered=1, unreadable=1)
    assert "SECRET" not in json.dumps(report) and not report["main_exposure_verified"]
    with pytest.raises(ValueError):
        i.write(b"\0\0\0\0")


def test_preview_permissions_and_report(tmp_path, monkeypatch):
    monkeypatch.setattr(a, "verify", lambda path: None)
    monkeypatch.setattr(a.pilot, "hotspot_address", lambda: "192.168.7.1")
    monkeypatch.setattr("builtins.input", lambda prompt: "")
    def run(address, profile, sink, *, request_video, observe, sample_seconds, stop_requested):
        assert address == "192.168.7.1" and profile == a.pilot.PROFILE
        assert request_video and observe == sink.observe and sample_seconds == 8
        assert not stop_requested()
        status(sink, a.ROBOT, a.time.monotonic())
        status(sink, a.MODE, a.time.monotonic())
        picture(sink)
        return 1
    monkeypatch.setattr(a.paired, "run", run)
    assert a.live(tmp_path) == 0
    file, = tmp_path.iterdir()
    assert os.stat(file).st_mode & 0o777 == 0o600
    assert json.loads(file.read_text())["pictures"] == 1


def test_audit_does_not_double_count_or_accept_motion(tmp_path):
    f = tmp_path / "sample"
    data = dict(date="a", complete=True, failure=None, motion_tested=False, motion_authorized=False,
                body_reports=10, joint_reports=0, joint_samples=0, joint_rejected=0,
                stats={"body_tag_rate_deg_s": -.2})
    f.write_text(json.dumps(data))
    assert a.audit([f])["angle_slopes_deg_s"] == [-.2, -.2]
    with pytest.raises(ValueError):
        a.audit([f, f])
    f.write_text(json.dumps(dict(data, motion_tested=True)))
    with pytest.raises(ValueError):
        a.audit([f])
