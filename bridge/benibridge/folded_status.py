"""Evaluate authenticated folded status. No connection or command interface."""
from .feedback import Feedback, ROBOT, MODE, POWER, BATCH


class Stop(RuntimeError):
    pass


class Guard:
    """Check each authenticated status, including intervening failures within a burst."""
    def __init__(self):
        self.feedback = Feedback()
        self.fault = None
        self.settled = None
        self.last = {}
        self.started = False
        self.tilt = None
        self.can_neutral = True
        self.body_yaw = None
        self.body_trace = None

    @property
    def control_enabled(self):
        """Whether control packets (including neutral) may have started."""
        return self.started

    def observe(self, topic, raw, now):
        if topic not in (ROBOT, MODE, POWER, BATCH):
            return
        try:
            self.feedback.observe(topic, raw, now)
            entry = self.feedback.latest.get(topic)
            self.sample(topic, entry[1] if entry else {}, now)
        except Exception:
            # AppCore absorbs callback exceptions, so keep the first failure.
            self.can_neutral = False
            self.fault = self.fault or "Unreadable status"

    def fail(self, reason, *, inhibit=False):
        self.fault = self.fault or reason
        if inhibit:
            self.can_neutral = False

    def sample(self, topic, fields, now):
        prev = self.last.get(topic)
        if topic in (ROBOT, MODE, POWER):
            if prev is not None and not 0 <= now - prev <= (1.65 if topic == POWER else .26):
                self.settled = None
                if self.started:
                    self.fail("Robot status interrupted")
            self.last[topic] = now
        if topic == MODE:
            for key, expected in dict(current_mode=1, sub_mode=0, is_locked=1, is_paused=0,
                                      ego_active=0, manual_state_byte0=0).items():
                if fields.get(key) != expected:
                    self.fail(f"Manual folded mode unconfirmed ({key})", inhibit=True)
        elif topic == ROBOT:
            if self.body_trace is not None:
                self.body_trace.append((now, fields.get("velocity"), fields.get("pitch_angle"),
                                        fields.get("roll_angle"), fields.get("gimbal_angle")))
            if fields.get("robot_state") != 0 or fields.get("abnormal_flags") != 0:
                self.fail("Folded body state unconfirmed", inhibit=True)
                return
            tilt = fields.get("pitch_angle"), fields.get("roll_angle")
            if None in tilt or max(map(abs, tilt)) > 100 or "gimbal_angle" not in fields:
                self.fail("Body attitude unavailable or excessive")
                return
            self.body_yaw = fields["gimbal_angle"]
            if self.tilt is None:
                self.tilt = tilt
            if any(abs(a-b) > 12 for a, b in zip(self.tilt, tilt)):
                self.fail("Body pitch or roll changed")
            v = fields.get("velocity")
            if v == 0:
                if self.settled is None:
                    self.settled = now
            elif v in (-1, 1) and not self.control_enabled:
                self.settled = None
            else:
                self.fail(f"Body velocity {v} cm/s")
        elif topic == POWER:
            if (not 26 <= fields.get("soc", 0) <= 100 or fields.get("abnormal_flags") != 0
                    or "power_bits" not in fields):
                self.fail("Power status unavailable or abnormal")
        elif topic == BATCH:
            if not fields or max(abs(fields[k]) for k in ("left_rad_s", "right_rad_s")) > .3:
                self.fail("Unexpected wheel report")

    def ready(self, now):
        if self.fault:
            raise Stop(self.fault)
        for key, limit in [(ROBOT, .26), (MODE, .26), (POWER, 1.65)]:
            if key not in self.last or not 0 <= now-self.last[key] <= limit:
                if self.started:
                    raise Stop("Robot status expired")
                return False
        return self.settled is not None and now-self.settled >= 1
