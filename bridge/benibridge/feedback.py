"""Read only the motion-related fields in authenticated status broadcasts."""
from __future__ import annotations

from collections import Counter
import math

ROBOT = "device/status/robot/status"
MODE = "device/status/scheduler/status"
POWER = "device/status/pmu/osd_status"
BATCH = "device/data/robot/sdk_sensor_batch"
FIELDS = {
    ROBOT: ("robot_state", "velocity", "pitch_angle", "gimbal_angle", "roll_angle", "abnormal_flags"),
    MODE: ("current_mode", "sub_mode", "is_locked", "is_paused", "ego_active"),
    POWER: ("soc", "power_bits", "abnormal_flags"),
}


def manual_steering(state):
    """Interpret the reported 14-byte Manual state, distinct from a mode request."""
    if (len(state) != 14 or state[0] > 1 or state[1] > 1 or state[2] > 1 or
            state[3] > 2 or state[4] & 0x78 or any(state[5:])):
        return None
    return state[0]


def _batch_type():
    """Nebi lacks this message. Decode documented V1 joint and IMU fields."""
    from google.protobuf import descriptor_pb2 as pb, descriptor_pool, message_factory
    file = pb.FileDescriptorProto(name="beni_feedback.proto", syntax="proto2")
    f = pb.FieldDescriptorProto
    for name, fields in [
        ("Imu", [(1, "sample_ts_ns", f.TYPE_UINT64), (2, "gyro", f.TYPE_FLOAT),
                 (3, "accel", f.TYPE_FLOAT), (4, "euler", f.TYPE_FLOAT),
                 (5, "online", f.TYPE_UINT32)]),
        ("Joint", [(1, "sample_ts_ns", f.TYPE_UINT64), (2, "position", f.TYPE_FLOAT),
                   (3, "velocity", f.TYPE_FLOAT), (4, "online_mask", f.TYPE_UINT32)]),
        ("Batch", [(1, "version", f.TYPE_UINT32), (2, "batch_seq", f.TYPE_UINT32),
                   (3, "body_imu", "Imu"), (4, "gimbal_imu", "Imu"), (5, "joints", "Joint")]),
        ("Envelope", [(2, "data", "Batch")]),
    ]:
        message = file.message_type.add(name=name)
        for tag, key, kind in fields:
            member = message.field.add(number=tag, name=key)
            member.label = f.LABEL_REPEATED if kind in (f.TYPE_FLOAT, "Joint", "Imu") else f.LABEL_OPTIONAL
            if isinstance(kind, str):
                member.type = f.TYPE_MESSAGE
                member.type_name = "." + kind
            else:
                member.type = kind
    pool = descriptor_pool.DescriptorPool()
    pool.Add(file)
    return message_factory.GetMessageClass(pool.FindMessageTypeByName("Envelope"))


class Feedback:
    def __init__(self):
        from nebi.catalog.registry import CATALOG
        self.types = {k: CATALOG.get_proto_class(k.removeprefix("device")) for k in FIELDS}
        self.types[BATCH] = _batch_type()
        self.counts = Counter()
        self.rejected = Counter()
        self.latest = {}
        self.last_seq = self.last_joint_ts = None
        self.joint_samples = ()
        self.joint_count = self.joint_missing_packets = 0
        self.joint_max_gap_ns = 0
        self.max_gap = Counter()
        self.angles = {}
        self.yaw_count = 0
        self.yaw_at = None
        self.yaw_max_gap = 0.0
        self.steering = Counter()

    def observe(self, topic, raw, now):
        if topic not in self.types:
            return
        if topic == BATCH:
            self.joint_samples = ()
        try:
            message = self.types[topic].FromString(raw)
            if not message.HasField("data"):
                raise ValueError()
            data = message.data
            if topic == BATCH:
                values = self._joints(data)
            else:
                values = {key: int(getattr(data, key)) for key in FIELDS[topic] if data.HasField(key)}
                if topic == ROBOT and "gimbal_angle" in values:
                    if not -32768 <= values["gimbal_angle"] <= 32767:
                        raise ValueError()
                    if self.yaw_at is not None:
                        self.yaw_max_gap = max(self.yaw_max_gap, now - self.yaw_at)
                    self.yaw_count += 1
                    self.yaw_at = now
                if topic == MODE and (values.get("current_mode"), values.get("sub_mode")) == (1, 0):
                    steering = manual_steering(data.sub_mode_state)
                    self.steering[steering] += 1
                    if steering is not None:
                        values["manual_state_byte0"] = steering
                if not values:
                    raise ValueError()
            if topic in self.latest:
                last = self.latest[topic][0]
                self.max_gap[topic] = max(self.max_gap[topic], now - last)
            self.counts[topic] += 1
            self.latest[topic] = now, values
            for key in ("pitch_angle", "gimbal_angle", "yaw_deg"):
                if key in values:
                    v = values[key] / (1 if key == "yaw_deg" else 10)
                    lo, hi = self.angles.get(key, (v, v))
                    self.angles[key] = min(lo, v), max(hi, v)
        except Exception:
            # A missing/corrupt sample cannot extend a previous reading's lifetime.
            self.rejected[topic] += 1
            self.latest.pop(topic, None)

    def _joints(self, data):
        if (data.version != 1 or not data.HasField("batch_seq") or not 1 <= len(data.joints) <= 2
                or self.last_seq is not None and not 0 < (data.batch_seq - self.last_seq) % 2**32 < 2**31):
            raise ValueError()
        # Commit the packet atomically. A valid tail must never obscure an
        # invalid timestamp or a moving wheel in the first of two readings.
        prior = self.last_joint_ts
        gap = self.joint_max_gap_ns
        samples = []
        for joint in data.joints:
            if (not joint.sample_ts_ns or joint.sample_ts_ns <= (prior or 0)
                    or len(joint.position) != 7 or len(joint.velocity) != 7
                    or joint.online_mask > 0x7f or joint.online_mask & 0x64 != 0x64
                    or not all(map(math.isfinite, [*joint.position, *joint.velocity]))):
                raise ValueError()
            if prior is not None:
                gap = max(gap, joint.sample_ts_ns-prior)
            prior = joint.sample_ts_ns
            samples.append((prior, math.degrees(joint.position[6]), joint.velocity[2], joint.velocity[5]))
        if self.last_seq is not None:
            self.joint_missing_packets += (data.batch_seq-self.last_seq) % 2**32 - 1
        self.last_seq = data.batch_seq
        self.last_joint_ts = prior
        self.joint_max_gap_ns = gap
        self.joint_samples = tuple(samples)
        self.joint_count += len(samples)
        return dict(yaw_deg=round(samples[-1][1], 2),
                    left_rad_s=max((s[2] for s in samples), key=abs),
                    right_rad_s=max((s[3] for s in samples), key=abs))

    def report(self, now):
        for topic, label in [(ROBOT, "Body"), (MODE, "Scheduler"), (POWER, "Power"), (BATCH, "Joints")]:
            at, values = self.latest.get(topic, (None, {}))
            age = f"{round((now-at)*1000)} ms" if at is not None else "unknown"
            yield (f"{label} samples={self.counts[topic]} rejected={self.rejected[topic]} "
                   f"age={age} max_gap_ms={round(1000*self.max_gap[topic])} "
                   + " ".join(f"{k}={v}" for k, v in values.items())).rstrip()
        for key, (lo, hi) in self.angles.items():
            yield f"{key} range {lo:.2f} to {hi:.2f} degrees."
        body_at, body = self.latest.get(ROBOT, (None, {}))
        current = "unknown"
        if "gimbal_angle" in body and 0 <= now - body_at <= .25:
            current = f"{body['gimbal_angle'] / 10:.1f} degrees"
        yield (f"Candidate yaw from body tag 6={current} samples={self.yaw_count} "
               f"max_gap_ms={round(1000*self.yaw_max_gap)}. Axis and centre unverified.")
        yield (f"Manual steering reports separate={self.steering[0]} "
               f"chassis follows camera={self.steering[1]} unknown={self.steering[None]}.")
        for issue in self.blockers(now):
            yield "Blocked. " + issue
        yield "No motor commands. No automatic calibration or motion authorization."

    def blockers(self, now):
        """Display-only diagnostics. A good sample cannot authorize motion."""
        for topic, limit, label in [(ROBOT, .25, "Body"), (MODE, 1.5, "Scheduler"),
                                    (POWER, 3, "Power"), (BATCH, .12, "Yaw encoder and wheel")]:
            sample = self.latest.get(topic)
            if sample is None or not 0 <= now - sample[0] <= limit:
                yield label + " feedback missing or stale."
                continue
            values = sample[1]
            if topic == ROBOT:
                if values.get("robot_state") != 3 or values.get("abnormal_flags") != 0:
                    yield "Robot inactive, abnormal or unknown."
                if abs(values.get("velocity", 100)) >= 10:
                    yield "Stationary body unconfirmed."
            elif topic == MODE:
                if (values.get("current_mode"), values.get("sub_mode")) != (1, 0):
                    yield "Manual camera mode unconfirmed."
                elif values.get("manual_state_byte0") != 0:
                    yield "Chassis steering unconfirmed."
                if values.get("is_locked") != 0 or values.get("is_paused") != 0:
                    yield "Posture locked, paused or unknown."
                if values.get("ego_active") != 0:
                    yield "Autonomous interaction not confirmed inactive."
            elif topic == POWER:
                if values.get("power_bits", 3) & 3:
                    yield "External power present, charging or power state unknown."
                if not 26 <= values.get("soc", 0) <= 100 or values.get("abnormal_flags") != 0:
                    yield "Battery readiness unconfirmed."
            elif max(abs(values[k]) for k in ("left_rad_s", "right_rad_s")) > .3:
                yield "Wheels moving."
