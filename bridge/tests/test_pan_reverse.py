"""In-memory direction changes with delayed feedback and no device connections."""
import pytest

pytest.importorskip("nebi")

from benibridge.pan_reverse import ReverseTrial
from benibridge.pan_smooth import SmoothGuard
from benibridge.pan_trial import Stop
from test_pan_tracking import Bench, movement


def bench():
    b = Bench()
    b.trial, b.guard = ReverseTrial(), SmoothGuard()
    return b


def active(b):
    return [v for _, v in b.output if v]


@pytest.mark.parametrize("lag", [.055, .095, .155])
@pytest.mark.parametrize("left", [18, 23, 25])
def test_controlled_reversal_over_observed_range(lag, left):
    b = bench()
    # 1.7° right from the last SWEEP, then observed three-request left gains.
    b.run(6, gain=17/18, lag=lag)
    assert b.trial.position == 17 and b.trial.prompt(6) == "smoothCenter"
    b.run(8, gain=left/18, lag=lag)
    assert b.trial.stage == "left" and active(b) == [6]*3
    b.run(gain=left/18, lag=lag)
    assert b.trial.phase == "done" and b.trial.prompt(12) == "smoothDone"
    assert active(b) == [6]*3 + [-6]*3
    assert b.trial.position == 17-left
    stats = b.trial.summary()
    assert stats["comparable"] and stats["mode"] == "reverse"
    assert stats["active_windows_ms"] == [60, 60]
    assert stats["neutral_gap_ms"] >= 1800
    assert all(v["hold_ms"] >= 150 for v in stats["input_by_side"].values())


@pytest.mark.parametrize("scenario", ["hold", "only centre", "skip centre", "brief centre",
                                      "wrong way", "centre interrupted", "short left"])
def test_no_implicit_second_turn(scenario):
    b = bench()
    def pose(t):
        if scenario == "wrong way":
            return -60 if t > 3 else 0
        if t < 6:
            return movement(t)
        if scenario == "hold":
            return 60
        if scenario == "only centre":
            return 0
        if scenario == "short left":
            return -50 if 8 < t < 8.13 else 0
        if scenario == "centre interrupted" and 6.8 <= t < 7:
            return 24
        start = {"brief centre": 6.75, "skip centre": 6, "centre interrupted": 7.8}[scenario]
        return round(max(-60, (60 if scenario == "skip centre" else 0)-400*max(0,t-start)))
    b.run(turn=pose, gain=1)
    assert active(b) == ([] if scenario == "wrong way" else [6]*3)
    assert b.trial.phase == "done" and not b.trial.summary()["comparable"]


@pytest.mark.parametrize("gain", [0, -.9, .35, 3])
def test_unconfirmed_abnormal_or_weak_first_response_blocks_reversal(gain):
    b = bench()
    with pytest.raises(Stop):
        b.run(gain=gain)
    assert active(b) == [6]*3 and b.trial.sides == [1]
    assert not b.trial.summary()["comparable"]


def test_released_first_turn_cannot_be_completed_or_reversed():
    b = bench()
    b.run(3.565, gain=1)
    assert active(b) == [6]
    b.trial.pose(3.562, 40)
    b.trial.pose(3.564, 60)
    b.run(gain=1)
    assert b.trial.phase == "done" and active(b) == [6]
    assert not b.trial.summary()["comparable"]


def test_left_missing_response_is_terminal():
    b = bench()
    b.run(8, gain=1)
    with pytest.raises(Stop, match="below threshold"):
        b.run(gain=0)
    assert active(b) == [6]*3 + [-6]*3
    assert not b.trial.summary()["comparable"]
    assert b.trial.rejected_response["requested"] == "left"


def test_late_center_cannot_cue_or_start_a_left_turn():
    b = bench()
    b.run(16.5, turn=lambda t: movement(t) if t < 6 else (60 if t < 15.4 else 0), gain=1)
    assert b.trial.ending and b.trial.prompt(16.5) == "smoothEnd"
    b.run(turn=lambda _: -60, gain=1)
    assert b.trial.phase == "done" and active(b) == [6]*3
    assert not b.trial.summary()["comparable"]


def test_late_unexpected_motion_while_waiting_for_center():
    b = bench()
    b.run(5, gain=1)
    b.angle += 18
    with pytest.raises(Stop, match="Unexpected motion"):
        b.run(gain=1)
    assert active(b) == [6]*3


def test_no_reversal_after_status_loss_or_stale_pose():
    for fault in (dict(pose=False), dict(skip=lambda t: True)):
        b = bench()
        b.run(7.8, gain=1)
        with pytest.raises(Stop, match="expired"):
            b.run(gain=1, **fault)
        assert active(b) == [6]*3


def test_wide_input_on_left_needs_recentre_and_fresh_gesture():
    b = bench()
    def pose(t):
        if t < 8:
            return movement(t)
        if t < 9.5:
            return round(-min(140, 500*(t-8), 500*(9.5-t)))
        return round(-min(60, 400*max(0,t-12)))
    b.run(11, turn=pose, gain=1)
    assert active(b) == [6]*3 and b.trial.pause_count == 1
    b.run(turn=pose, gain=1)
    assert b.trial.summary()["comparable"] and active(b) == [6]*3 + [-6]*3
