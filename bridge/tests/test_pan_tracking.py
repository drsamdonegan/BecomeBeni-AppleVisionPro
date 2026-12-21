"""Time-scripted stock telemetry and worn-headset inputs. No network use."""
from collections import deque
import hmac

import pytest

pytest.importorskip("nebi")

from benibridge.feedback import ROBOT, MODE, POWER
from benibridge.pan_trial import Stop, Headset
from benibridge.pan_tracking import TrackingTrial, TrackingGuard, change, DURATION


def movement(t):
    # Centre, right, centre, left and finally centre. Ramps take 0.5s.
    right = min(max(0., t-3), .5, max(0., 6.5-t))
    left = min(max(0., t-9), .5, max(0., 12.5-t))
    return round(120*right - 160*left)


class Bench:
    """A simple delayed rate model. Unit is 0.1 degree, tick is 5ms."""
    def __init__(self, angle=1795):
        self.guard = TrackingGuard()
        self.trial = TrackingTrial()
        self.angle = angle
        self.index = 0
        self.pending = deque()
        self.output = []
        self.last_sample = 0

    def run(self, seconds=19, *, turn=movement, gain=6, bias=0, lag=.095, period=20,
            skip=None, send=True, pose=True):
        for i in range(self.index, round(seconds*200)):
            self.index = i+1
            now = i/200
            while self.pending and self.pending[0][0] <= now:
                self.angle -= self.pending.popleft()[1]
            if (i % period == 0 or i == 0) and (skip is None or not skip(now)):
                angle = (round(self.angle+bias*now)+1800) % 3600 - 1800
                self.guard.sample(ROBOT, dict(robot_state=0, velocity=0, abnormal_flags=0,
                                  pitch_angle=-11, roll_angle=-4, gimbal_angle=angle), now)
                self.guard.sample(MODE, dict(current_mode=1, sub_mode=0, is_locked=1,
                                  is_paused=0, ego_active=0, manual_state_byte0=0), now)
                self.guard.sample(POWER, dict(soc=70, abnormal_flags=0, power_bits=0), now)
                self.last_sample = now
            if pose and i % 5 == 0:
                self.trial.pose(now, turn(now))
            self.trial.tick(now, self.guard)
            if send and i % 4 == 0:
                side = self.trial.command(now, self.guard)
                if side is not None:
                    self.output.append((now, side))
                if side:
                    self.pending.append((now+lag, gain*side))
            if self.trial.phase == "done":
                return


@pytest.mark.parametrize("sign", (1, -1))
@pytest.mark.parametrize("bias", (-1.5, 0, 2.3))
@pytest.mark.parametrize("lag", (.055, .105, .15))
def test_track_slow_turns_and_returns(sign, bias, lag):
    b = Bench()
    b.run(turn=lambda t: sign*movement(t), bias=bias, lag=lag)
    assert b.trial.phase == "done"
    assert b.trial.returns == 2
    assert b.trial.held_returns == (["right", "left"] if sign > 0 else ["left", "right"])
    assert b.trial.final_centered
    assert 60 <= b.trial.peak <= 100
    assert abs(b.trial.position) <= 16
    assert b.trial.sides[0] == sign
    assert b.trial.sides[-1] == sign
    assert all(1 <= s["frames"] <= 7 for s in b.trial.steps)
    assert all(s["settled_after_neutral_ms"] >= 185 for s in b.trial.steps)
    assert sum(abs(s) for _, s in b.output) <= 80
    assert b.output[-1][1] == 0
    assert all(t < b.trial.deadline for t,s in b.output if s)


@pytest.mark.parametrize("bias", (-1.5, 0, 2.3))
def test_sensor_drift_and_head_noise_cannot_initiate_motion(bias):
    b = Bench()
    b.run(turn=lambda t: int(12*(1 if int(t*7)%2 else -1)), bias=bias)
    assert b.trial.phase == "done" and not b.trial.sides
    assert not any(side for _,side in b.output)


def held(t):
    return round(min(100, max(0, (t-3)*220)))


def test_holding_does_not_run_away_or_autorecentre():
    b = Bench()
    b.run(turn=held, bias=2.2)
    assert 84 <= b.trial.position <= 112
    assert all(s >= 0 for _,s in b.output)
    assert not any(s for t,s in b.output if t > 6)
    assert not b.trial.held_returns and not b.trial.final_centered


def test_crossing_zero_on_the_way_left_is_not_a_return():
    b = Bench()
    b.run(turn=lambda t: round(60*min(1, max(0, 2*(t-3))) - 120*min(1, max(0, 2*(t-7)))))
    assert b.trial.position < -40
    assert b.trial.held_returns == [] and not b.trial.final_centered


def test_late_look_forward_does_not_score_or_move_after_the_deadline():
    b = Bench()
    b.run(turn=lambda t: min(held(t), max(0, round((17.3-t)*400))))
    assert not b.trial.held_returns and not b.trial.final_centered
    assert b.trial.position > 75 and all(s >= 0 for _, s in b.output)


@pytest.mark.parametrize("gain", [0, -6, 22])
def test_missing_wrong_or_excessive_response_stops_before_another_burst(gain):
    b = Bench()
    with pytest.raises(Stop):
        b.run(gain=gain)
    assert b.trial.sides == [1]
    assert sum(abs(s) for _,s in b.output) <= 7


def test_idle_heading_shift_and_stale_status_stop():
    b = Bench()
    b.run(3)
    b.angle += 13
    with pytest.raises(Stop, match="Unexpected motion"):
        b.run()
    assert not b.trial.sides
    with pytest.raises(Stop, match="expired"):
        Bench().run(skip=lambda t: 3.3 < t < 4.0)


def test_tracking_loss_in_motion_no_automatic_reversal():
    b = Bench()
    b.run(3.38)
    assert b.trial.direction
    with pytest.raises(Stop, match="expired"):
        b.run(pose=False)
    assert -1 not in b.trial.sides


def test_gap_between_control_writes_fails_closed():
    b = Bench()
    b.run(3.38)
    assert b.trial.direction
    with pytest.raises(Stop, match="heartbeat"):
        b.run(send=False)


def test_tracking_prompt_and_clock_are_bounded():
    b = Bench()
    assert b.trial.prompt(0) == "trackWait"
    b.run(.5)
    assert b.trial.prompt(.5) == "trackCheck"
    b.run(1.5)
    assert b.trial.prompt(1.5) == "trackCenter"
    b.run(2.5)
    assert b.trial.prompt(2.5) == "track15"
    assert b.trial.deadline == 2+DURATION
    b.run(17.2)
    assert b.trial.prompt(17.2) == "trackEnd"
    b.run()
    assert b.trial.prompt(19) == "trackDone"


def test_wraparound_and_tracking_range():
    assert change(-1795, 1790) == 15 and change(1795, -1790) == -15
    b = Bench()
    b.run(3.1)
    with pytest.raises(Stop, match="16 degrees"):
        b.trial.pose(3.1, 161)


@pytest.mark.parametrize("reading,reason", [
    (-319, "below threshold"), (-320, "below threshold"), (-321, "below threshold"),
    (-322, "below threshold"), (-316, "opposite direction"), (-400, "excessive travel")])
def test_failed_right_response_is_not_counted_as_a_step(reading, reason):
    trial, guard = TrackingTrial(), TrackingGuard()
    trial.neutral_since = 4.2
    trial.baseline, trial.frames = -320, 7
    trial.baseline_at = 3.993
    trial.sides = [1]
    guard.readings.extend([(4.285, reading), (4.458, reading), (4.569, reading)])
    with pytest.raises(Stop, match=reason):
        trial._measure(4.57, guard)
    assert trial.summary()["rejected_response"]["change_toward_request_tenths"] == -320-reading
    assert not trial.steps and trial.position == 0


@pytest.mark.parametrize("tracking", [False, True])
def test_control_modes_cannot_be_mixed(tracking):
    session = "12345678-1234-4567-abcd-1234567890ab"
    key = b"012345678912"
    link = Headset(key, tracking=tracking)
    peer = ("192.168.7.2", 33333)

    def submit(text):
        payload = f"pan1 {session} {text}".encode()
        return link.read(payload + hmac.digest(key, payload, "sha256"), peer, .02)

    submit("hello")
    prefix = "t" if tracking else ""
    for i, (value, expected) in enumerate([("wait", None), ("-78", -78)], 1):
        link.ask("trackWait" if tracking else "wait", 0)
        assert submit(f"pose {i} {link.pending[i][0]} {prefix}{value}") == (0, expected)
    link.ask("trackWait" if tracking else "wait", 0)
    with pytest.raises(Stop):
        submit(f"pose 3 {link.pending[3][0]} {'' if tracking else 't'}78")
