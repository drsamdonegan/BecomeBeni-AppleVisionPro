"""Synthetic delayed motion, with no robot or headset connection."""
import pytest

pytest.importorskip("nebi")

from benibridge.pan_smooth import LeftTrial, SmoothGuard, SmoothTrial
from benibridge.pan_trial import Stop, words
from benibridge import paired_runtime
from test_pan_tracking import Bench, held


def turn(t):
    def ramp(start):
        return min(1, max(0, (t-start)*1.8), max(0, (start+3.55-t)*1.8))
    return round(60*(ramp(3) - ramp(9)))


def bench():
    b = Bench()
    b.trial, b.guard = SmoothTrial(), SmoothGuard()
    return b


def test_smooth_allowlist_only_changes_channel_two():
    if not paired_runtime.ROOT.exists():
        pytest.skip("optional pinned transport missing")
    _, media = paired_runtime.load()
    allow = words(media, smooth=True)
    assert set(allow) == set(range(-6, 7))
    for rate, word in allow.items():
        parsed = media.RcHeartbeat.unpack(word)
        assert parsed.ch2 == 1000 + 30*rate
        parsed.ch2 = 1000
        assert parsed.pack() == words(media)[0]


@pytest.mark.parametrize("lag", [.055, .095, .125, .155])
@pytest.mark.parametrize("sign", [-1, 1])
def test_simulated_smoother_turns_in_both_directions(lag, sign):
    b = bench()
    b.run(turn=lambda t: sign*turn(t), gain=7/6, lag=lag)
    trial = b.trial
    assert trial.phase == "done"
    assert trial.sides == [sign, -sign, -sign, sign]
    assert all(s["frames"] > 7 and s["first_progress_ms"] for s in trial.steps)
    assert all(s["end"] == "target" and s["short_waits"] <= 2 for s in trial.steps)
    assert trial.returns == 2 and len(trial.held_returns) == 2
    assert abs(trial.position) <= 10 and trial.peak <= 70
    assert max(abs(value) for _,value in b.output) <= 6
    assert 0 < trial.total_units <= 480 and abs(trial.net_units) <= 126
    assert b.output[-1][1] == 0
    for (t, old), (u, new) in zip(b.output, b.output[1:]):
        assert old*new >= 0
        assert abs(new) <= abs(old) + 1
        if new:
            assert u < trial.deadline


@pytest.mark.parametrize("gain", [0, -1, 4])
def test_blind_or_reversed_high_gain_never_continues(gain):
    b = bench()
    with pytest.raises(Stop):
        b.run(turn=held, gain=gain, lag=.055)
    assert b.trial.sides == [1]
    assert len([v for t,v in b.output if v]) <= 7


@pytest.mark.parametrize("bias", [-2, 0, 2])
def test_no_drift_trigger_and_no_auto_return(bias):
    b = bench()
    b.run(turn=lambda t: 12 if int(t*4)%2 else -12, bias=bias)
    assert b.trial.phase == "done" and not b.trial.sides
    b = bench()
    b.run(turn=held, gain=7/6, bias=bias)
    assert all(v >= 0 for t,v in b.output)
    assert all(t < 6 for t,v in b.output if v)
    assert b.trial.position > 75


@pytest.mark.parametrize("offset", [-25, -22, -20, 20, 22, 25])
def test_offset_during_countdown_cannot_authorise_motion(offset):
    b = bench()
    b.run(turn=lambda t: round(offset*min(1, t*3)), gain=7/6)
    assert b.trial.phase == "done" and not b.trial.sides


def test_sweep_reversal_does_not_ramp_through_neutral():
    b = bench()
    b.run(3.36, turn=turn, gain=7/6, lag=.055)
    assert b.trial.direction == 1
    t = b.index/200
    b.trial.pose(t, b.trial.yaw-15)
    assert b.trial.command(t, b.guard) == 0
    assert b.trial.phase == "observe" and not b.trial.resume


def test_heartbeat_gap_fails_closed_in_a_sweep():
    b = bench()
    b.run(3.36, turn=turn, gain=7/6)
    assert b.trial.direction == 1
    with pytest.raises(Stop, match="heartbeat"):
        b.run(turn=turn, send=False)


def test_pose_loss_never_restarts():
    b = bench()
    b.run(3.36, turn=turn, gain=7/6)
    with pytest.raises(Stop, match="expired"):
        b.run(turn=turn, pose=False)
    assert b.trial.sides == [1]


def test_missing_telemetry_fails_closed():
    b = bench()
    with pytest.raises(Stop, match="expired"):
        b.run(turn=turn, gain=7/6, skip=lambda t: t >= 3.3)
    assert sum(v != 0 for t, v in b.output) <= 7


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("bias", [-4, -2.73, 2.73, 4])
def test_drift_alone_cannot_confirm_a_sweep(sign, bias):
    b = bench()
    with pytest.raises(Stop, match="below threshold"):
        b.run(turn=lambda t: sign*held(t), gain=0, bias=bias)
    assert b.trial.sides == [sign] and not b.trial.steps
    assert sum(v != 0 for _, v in b.output) <= 7


@pytest.mark.parametrize("lag", [.055, .095, .125, .155])
@pytest.mark.parametrize("gain", [5.75, 7, 8.33])
def test_reference_sweep_uses_only_previously_observed_rate(lag, gain):
    b = bench()
    b.trial = SmoothTrial(sweep=True)
    b.run(turn=turn, gain=gain/6, lag=lag)
    assert b.trial.phase == "done"
    # Four packets or fewer can leave both excursions below the 3° hold
    # scoring threshold. Check both entries and all four phases directly.
    assert b.trial.returns == 2 and b.trial.sides == [1, -1, -1, 1]
    assert all(abs(step["estimate_tenths"]) <= 16 for step in b.trial.steps[1::2])
    assert set(v for _, v in b.output) == {-6, 0, 6}
    assert b.trial.summary()["mode"] == "sweep"
    assert all(1 <= s["frames"] <= 4 for s in b.trial.steps)
    assert abs(b.trial.position) <= 10
    assert b.trial.total_units <= 480


@pytest.mark.parametrize("gain", [0, -7, 16])
def test_reference_sweep_stops_on_missing_reversed_or_excessive_progress(gain):
    b = bench()
    b.trial = SmoothTrial(sweep=True)
    with pytest.raises(Stop):
        b.run(turn=turn, gain=gain/6, lag=.095)
    assert b.trial.sides == [1] and not b.trial.steps
    assert sum(v != 0 for _, v in b.output) <= 7


def test_reference_sweep_limits_and_no_live_fallback():
    with pytest.raises(ValueError):
        SmoothTrial(sweep=True, live=True)
    trial = SmoothTrial(sweep=True)
    for yaw in (-130, 130):
        trial.yaw = yaw
        assert abs(trial.target) == 60


@pytest.mark.parametrize("profile", ["track", "smooth", "sweep"])
@pytest.mark.parametrize("sign", [-1, 1])
def test_wide_turn_pauses_and_requires_new_input(profile, sign):
    b = Bench() if profile == "track" else bench()
    if profile == "sweep":
        b.trial = SmoothTrial(sweep=True)
    gain = 7 if profile == "track" else 7/6

    def angles(t):
        # Wide turn after a completed small turn. Brief recenter followed
        # by another excursion must restart the one-second hold.
        points = [(0, 0), (3, 0), (3.4, 60), (5.5, 60), (6, 145), (7, 145),
                  (7.5, 0), (7.9, 0), (8.1, 40), (8.3, 0), (11, 0),
                  (11.5, -60), (19, -60)]
        for (a, start), (z, end) in zip(points, points[1:]):
            if t <= z:
                return sign*round(start+(end-start)*(t-a)/(z-a))

    b.run(6.7, turn=angles, gain=gain)
    deadline = b.trial.deadline
    assert b.trial.paused and b.trial.prompt(6.7).endswith("Center")
    b.run(8.8, turn=angles, gain=gain)
    assert b.trial.paused
    b.run(10.8, turn=angles, gain=gain)
    assert not b.trial.paused and b.trial.needs_input
    assert b.trial.pause_count == 1
    assert not any(v for t,v in b.output if 6 <= t <= 10.8)
    b.run(turn=angles, gain=gain)
    assert any(v*sign < 0 for t,v in b.output if t > 11)
    assert b.trial.phase == "done" and b.trial.deadline == deadline


@pytest.mark.parametrize("sign", [-1, 1])
def test_wide_input_during_active_sweep_neutralises_immediately(sign):
    b = bench()
    b.run(3.36, turn=lambda t: sign*turn(t), gain=7/6)
    assert b.trial.direction == sign
    b.trial.pose(3.36, sign*80)
    b.trial.pose(3.39, sign*122)
    assert b.trial.command(3.39, b.guard) == 0
    assert b.trial.paused and not b.trial.resume
    with pytest.raises(Stop, match="16 degrees"):
        b.trial.pose(3.42, sign*161)


def test_pause_cannot_extend_deadline_or_disable_watchdogs():
    b = bench()
    b.run(turn=lambda t: round(min(150, max(0, t-3)*300)), gain=7/6)
    assert b.trial.phase == "done" and b.trial.paused
    assert not any(v for t,v in b.output if t > 3.45)
    b = bench()
    with pytest.raises(Stop, match="expired"):
        b.run(turn=lambda t: round(min(150, max(0, t-3)*300)),
              gain=7/6, skip=lambda t: t > 6)


def test_no_second_outward_burst_after_measured_35_tenths():
    b = bench()
    b.trial = SmoothTrial(sweep=True)
    # Four 18% requests produced 3.5° in the physical test. A held or
    # increasing right request must not send the second group of four.
    b.run(turn=lambda t: round(min(80, max(0, t-3)*400)), gain=8.75/6)
    assert b.trial.sides == [1]
    assert b.trial.position == 35 and b.trial.counts[1] == 4
    assert b.trial.counts[-1] == 0


def test_overshoot_is_still_a_hard_stop():
    b = bench()
    b.trial = SmoothTrial(sweep=True)
    with pytest.raises(Stop, match="excessive travel"):
        b.run(turn=lambda t: round(min(80, max(0, t-3)*400)), gain=14/6)
    assert b.trial.rejected_response["change_toward_request_tenths"] == 56


@pytest.mark.parametrize("sign", [-1, 1])
def test_unconfirmed_short_return_does_not_trigger_another_burst(sign):
    # 15:21 physical result and its mirror. Scripted headset timing, since
    # the private report records output and body readings only.
    b = bench()
    b.trial = SmoothTrial(sweep=True)

    def small(t):
        return sign*round(min(50, max(0, (t-3)*220), max(0, (8.3-t)*220)))

    b.run(7, turn=small, gain=17/18)
    assert b.trial.position == 17*sign
    with pytest.raises(Stop, match="below threshold"):
        b.run(turn=small, gain=0)
    assert [v for _, v in b.output if v] == [6*sign]*3 + [-6*sign]*2
    assert b.trial.final_centered and not b.trial.pause_count
    assert b.trial.rejected_response["change_toward_request_tenths"] == 0
    assert b.trial.position == 17*sign and not b.trial.returns


def left_bench():
    b = bench()
    b.trial = LeftTrial()
    return b


@pytest.mark.parametrize("yaw", [-45, -50, -60, -100])
def test_one_left_only_then_disarm(yaw):
    b = left_bench()
    def gesture(t):
        return round(yaw*min(1, max(0, (t-3)*3), max(0, (3.95-t)*3)))
    b.run(turn=gesture, gain=7/6)
    assert [v for _,v in b.output if v] == [-6]*3
    assert b.trial.sides == [-1] and b.trial.position == -21
    assert b.trial.phase == "done" and b.trial.prompt(5) == "smoothDone"
    assert b.trial.summary()["mode"] == "left"
    assert b.trial.summary()["active_window_ms"] == 60
    assert b.output[-1][0] >= b.trial.neutral_at + .89


@pytest.mark.parametrize("yaw", [0, 60, -44, -124])
def test_left_ignores_centre_right_small_or_too_wide(yaw):
    b = left_bench()
    b.run(turn=lambda t: round(yaw*min(1, max(0, (t-3)*4))))
    assert b.trial.phase == "done" and not b.trial.sides
    assert not any(v for _,v in b.output)


def test_left_needs_uninterrupted_hold():
    b = left_bench()
    b.run(turn=lambda t: -50 if 3 < t < 4 and int(t*10)%2 else 0)
    assert not b.trial.sides
    stats = b.trial.summary()["input"]
    assert stats["left_tenths"] == 50 and 0 < stats["longest_hold_ms"] < 150
    assert "150 ms" in stats["result"]


def test_left_angle_summary_excludes_setup_and_disarmed_poses():
    b = left_bench()
    b.run(turn=lambda t: 21 if t < 1 else -60 if t >= 3 else 0, gain=1)
    stats = b.trial.summary()["input"]
    assert stats["left_tenths"] == 60 and stats["right_tenths"] == 0
    assert stats["longest_hold_ms"] >= 150 and stats["samples"] > 0
    assert stats["result"] == "Left gesture accepted"
    assert not any(isinstance(v, list) for v in stats.values())


def test_left_summary_distinguishes_no_motion_from_failed_response():
    b = left_bench()
    b.run(turn=lambda t: -40 if t >= 3 else 0)
    stats = b.trial.summary()["input"]
    assert stats["samples"] > 500 and stats["left_tenths"] == 40
    assert "below 4.5" in stats["result"] and stats["longest_hold_ms"] == 0
    assert b.trial.phase == "done" and not b.trial.rejected_response
    assert not any(v for _,v in b.output)


def test_left_released_between_ticks_cannot_resume():
    b = left_bench()
    while not b.trial.sides and b.index < 800:
        b.run((b.index+1)/200, turn=lambda t: -50 if t >= 3 else 0, gain=1)
    t = b.output[-1][0]
    b.trial.pose(t+.001, -44)
    b.trial.pose(t+.002, -50)
    b.run(turn=lambda _: -50, gain=1)
    assert [v for _,v in b.output if v] == [-6]
    assert b.trial.reason == "released"
    assert b.trial.phase == "done"


@pytest.mark.parametrize("gain", [0, -1, 3])
def test_left_stops_on_missing_reversed_or_excessive_travel(gain):
    b = left_bench()
    with pytest.raises(Stop):
        b.run(turn=lambda t: -turn(t), gain=gain)
    assert [v for _,v in b.output if v] == [-6]*3
    assert not b.trial.steps and b.trial.ending


def test_left_checks_for_late_motion_after_settling():
    b = left_bench()
    b.run(4, turn=lambda t: -turn(t), gain=1)
    assert b.trial.steps and b.trial.prompt(4) == "smoothEnd"
    b.angle += 15
    with pytest.raises(Stop, match="Unexpected motion"):
        b.run(turn=lambda t: -turn(t), gain=1)
    assert [v for _,v in b.output if v] == [-6]*3


def test_left_settles_then_ends_without_waiting_out_countdown():
    # Approximate 16:14 measurement. Align the response to first output.
    # Headset timing before acceptance is synthetic. No stored pose history.
    b = left_bench()
    def gesture(t):
        return -51 if t >= 3 else 0
    while not b.trial.sides and b.index < 800:
        b.run((b.index+1)/200, turn=gesture, gain=0)
    start = b.output[-1][0]
    # Rounded to 5 ms ticks. The heading continues to change after neutral.
    readings = {20: 0, 95: 12, 205: 18, 320: 18, 395: 19, 505: 19,
                620: 19, 695: 19, 805: 19}
    for dt in range(5, 1001, 5):
        if dt in readings:
            b.angle = 1795 + readings[dt]
        b.run(start+(dt+5)/1000, turn=gesture, gain=0, period=1,
              skip=lambda t: round((t-start)*1000) not in readings)
        if b.trial.phase == "done":
            break
    assert [v for _,v in b.output if v] == [-6]*3
    assert b.trial.phase == "done" and .95 <= dt/1000 < 1
    assert b.trial.position == -18 and len(b.trial.steps) == 1
    assert b.trial.steps[0]["settled_after_neutral_ms"] == 260


@pytest.mark.parametrize("offset,allowed", [(17, 2), (18, 2), (25, 2), (29, 2), (30, 3)])
def test_sweep_never_rounds_short_returns_up_to_three(offset, allowed):
    # Simulated outward response, then a fresh gesture back to centre.
    b = bench()
    b.trial = SmoothTrial(sweep=True)
    def gesture(t):
        return round(min(60, max(0, (t-3)*400), max(0, (7-t)*400)))
    b.run(6, turn=gesture, gain=offset/24)
    assert b.trial.position == offset and b.trial.counts[1] == 4
    b.run(turn=gesture, gain=1)
    assert b.trial.phase == "done" and b.trial.sides == [1, -1]
    assert b.trial.counts[-1] == allowed
