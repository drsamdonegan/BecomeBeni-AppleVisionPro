"""COMBO with the measured dynamics: pan about +-8 deg (0.24 s), wheels through a curve, 0.21 s pictures."""
import math

import pytest

from benibridge import standing_combo as sc, standing_look as look
from test_standing_nod import runtime  # noqa: F401
from test_standing_look import Rows

CURVE = [[80, 5.], [160, 13.], [280, 25.], [400, 37.]]


def wheels_cal():
    return look.Calibration(channel=1, deg_s_per_count=.095, dead_counts=30, min_counts=40, sign=1,
                            delay=.15, max_counts=400, slew_counts=27, curve=CURVE)


class Pic:
    def __init__(self):
        self.value, self.last_good = 0., 0.

    def blind(self, now):
        return False

    def rate(self):
        return 0.


def simulate(head, seconds=8., cal=None, table=None):
    """head(t) -> deg. Returns control, samples [(t, head, camera, pan deg, wheel offset)]."""
    cal = cal or wheels_cal()
    table = table or sc.PanTable()
    c = sc.ComboControl(cal, table, True, look.KP, 37.)
    pic, body, pan, rate = Pic(), 0., 0., 0.
    history, out, sent = [(0., 0.)], [], (0, 0)
    queue = []                                         # (time it acts, wheel offset)
    for i in range(int(seconds/.005)):
        t = i*.005
        if i % 4 == 0:
            sent = c.step(t, head(t), pic, True)
            queue.append((t + cal.delay, sent[0]))
        acting = 0
        for at, off in queue:
            if at <= t:
                acting = off
        want = cal.rate(acting)
        rate += (want - rate)*.005/.12
        body += rate*.005
        pan += (table.angle(sent[1]) - pan)*.005/sc.PAN_LAG
        history.append((t, body + pan))
        if i % 3 == 0:                                  # a picture every 15 ms, 0.21 s old
            seen = [y for tt, y in history if tt <= t - look.PICTURE_AGE]
            pic.value, pic.last_good = (seen[-1] if seen else 0.), t
        out.append((t, head(t), body + pan, pan, sent[0]))
    return c, out


def step_to(deg, at=1., rate=60.):
    return lambda t: 0. if t < at else math.copysign(min(abs(deg), rate*(t - at)), deg)


def test_a_5_degree_glance_uses_the_pan_alone():
    c, out = simulate(lambda t: 5. if 1. < t < 1.8 else 0., seconds=5.)
    assert all(w == 0 for *_, w in out)
    assert max(s[2] for s in out) == pytest.approx(5., abs=1.)


def test_a_look_held_off_centre_moves_the_body_after_a_second():
    c, out = simulate(step_to(5.), seconds=8.)
    assert all(w == 0 for t, *_, w in out if t < 2.)
    assert abs(out[-1][3]) < 2.5 and out[-1][2] == pytest.approx(5., abs=1.)


def test_head_still_means_wheels_and_pan_silent():
    c, out = simulate(lambda t: 0.)
    assert all(w == 0 and p == 0 for *_, p, w in out)


def test_a_40_degree_turn_saturates_the_pan_then_unwinds_as_the_body_arrives():
    c, out = simulate(step_to(40.), seconds=10.)
    early = [p for t, _, _, p, _ in out if 1.1 < t < 1.5]
    assert max(early) > 6.                               # the pan takes the first part fast
    assert any(w for *_, w in out)
    end = [s for s in out if s[0] > 8.]
    assert abs(end[-1][2] - 40.) < 2.                    # camera there
    assert abs(end[-1][3]) < 1.5                         # pan back near centre: the body did it
    assert all(w == 0 for *_, w in end)                  # no hunting at the end
    assert c.entries <= 2


def test_a_reversal_goes_through_centre():
    def head(t):
        return 0. if t < 1 else 30. if t < 4 else -30.
    c, out = simulate(head, seconds=9.)
    offs = [w for *_, w in out]
    for a, b in zip(offs, offs[1:]):
        assert not (a and b and (a > 0) != (b > 0))      # never straight from right to left
    assert out[-1][2] == pytest.approx(-30., abs=2.5)


def test_pan_table_is_monotone_and_never_past_the_verified_offset():
    t = sc.PanTable(((20, 3.9), (40, 3.5), (60, 8.)), max_counts=40)
    assert t.max_counts == 40 and t.range_deg == 3.9
    assert t.counts(10.) == 20 and t.counts(-1.95) == -10 and t.angle(20) == 3.9


def test_combo_words_carry_both_channels_and_refuse_the_rest(runtime):  # noqa: F811
    _, media = runtime
    cal, table = wheels_cal(), sc.PanTable()
    w = sc.ComboWords(media, cal.offsets(), table.offsets(), 31)
    hb = media.RcHeartbeat.unpack(w[(5, (-400, 60))])
    assert (hb.ch0, hb.ch1, hb.ch2, hb.ch3) == (1000, 600, 1060, 31 + 5)
    assert w[(3, 0)] == w[3] and w.get((0, (410, 0))) is None and w.get((0, (0, 62))) is None
    assert w.get((32, (0, 0))) is None


def test_look_view_defaults_to_combo_and_keeps_wheels_and_pan(tmp_path, runtime):  # noqa: F811
    v = look.LookView(tmp_path)
    v.parse("HEADLOOK")
    assert v.mode == "COMBO" and v.table.range_deg == 8. and "COMBO" in v.settings()
    v.audit(runtime[1])
    assert isinstance(v.make_trial(.1, 1.).turn, sc.ComboControl)
    v.parse("HEADLOOK WHEELS")
    assert v.mode == "WHEELS" and isinstance(v.make_trial(.1, 1.).turn, look.TurnControl)
    v.parse("HEADLOOK PAN")
    assert v.mode == "PAN" and isinstance(v.make_trial(.1, 1.).turn, look.PanControl)


def test_the_report_splits_pan_and_wheels():
    from collections import Counter
    trial = look.LookFollow(6., cal=wheels_cal(), pan_table=sc.PanTable())
    c, out = simulate(step_to(40.), seconds=6.)
    trial.turn = c
    trial.follow_at, trial.follow_end, trial.began = 1., 6., 0.

    class Link:
        turn_sent = Counter({0: 5, (100, 20): 3, (400, 60): 2})

    class Sender:
        yaw_tags, held = [], 0

    class Runner:
        link, sender = Link(), Sender()
    rep = look.look_report(Runner(), trial)
    combo = rep["combo"]
    assert rep["mode"] == "COMBO" and combo["pan_motion_deg"] > 8 and combo["wheel_motion_deg"] > 25
    assert 0 < combo["pan_share"] < .5 and combo["wheel_starts_per_min"] > 0
    assert combo["pan_offsets_sent"] == {"0": 5, "20": 3, "60": 2}
    assert rep["turn"]["at_cap_share"] == .2


def combo_following():
    trial = look.LookFollow(lead=0., cal=wheels_cal(), pan_table=sc.PanTable())
    trial.phase, trial.started, trial.began = "follow", 0., 0.
    trial.yaw.value, trial.yaw.last_good = 0., 0.
    return trial


def test_combo_late_check_ignores_the_head_pan_still_moving():
    trial = combo_following()
    trial.turn.wheels.centred_at = 1.
    trial.turn._pan(1.75, 60)                                   # the pan swings 8 degrees now
    trial.yaw.series = [(1.6, 0., 0, 0, 1), (1.8, 2., 0, 0, 1)]    # camera 10 deg/s: the pan
    trial.yaw.last_good = 1.8
    trial._turn_stops(1.81, Rows())
    assert trial.reason is None and trial.late_checked != 1.


def test_combo_late_check_still_stops_a_body_that_keeps_turning():
    trial = combo_following()
    trial.turn.wheels.centred_at = 1.
    trial.yaw.series = [(1.6, 0., 0, 0, 1), (1.8, 2., 0, 0, 1)]    # pan still: the body turns
    trial.yaw.last_good = 1.8
    trial._turn_stops(1.81, Rows())
    assert trial.reason is None                                  # one reading: look again
    trial.yaw.series += [(2.1, 3.5, 0, 0, 1), (2.3, 5., 0, 0, 1)]   # still turning 0.5 s later
    trial.yaw.last_good = 2.3
    trial._turn_stops(2.31, Rows())
    assert trial.phase == "settle" and trial.reason.startswith("Still turning")


def test_combo_one_fast_reading_that_settles_does_not_stop():
    trial = combo_following()
    trial.turn.wheels.centred_at = 1.
    trial.yaw.series = [(1.6, 0., 0, 0, 1), (1.8, 2., 0, 0, 1)]
    trial.yaw.last_good = 1.8
    trial._turn_stops(1.81, Rows())
    trial.yaw.series += [(2.1, 2.1, 0, 0, 1), (2.3, 2.15, 0, 0, 1)]  # the coast ended
    trial.yaw.last_good = 2.3
    trial._turn_stops(2.31, Rows())
    assert trial.reason is None and trial.late_checked == 1.


def wheel_starts(out):
    n, prev = 0, 0
    for *_, w in out:
        n += bool(w and not prev)
        prev = w
    return n


def test_a_slow_60_degree_sweep_starts_the_wheels_once():
    for rate in (15., 30.):
        c, out = simulate(lambda t: 0. if t < 1 else min(60., rate*(t - 1)), seconds=10.)
        assert wheel_starts(out) == 1, rate
        assert abs(out[-1][2] - 60.) < 1.5


def test_back_and_forth_at_half_a_hertz_starts_once_per_direction():
    c, out = simulate(lambda t: 20*math.sin(math.pi*t), seconds=8.)
    assert wheel_starts(out) <= 9                       # 4 cycles: one start each way, at most


def test_pose_jitter_on_a_held_look_does_not_cycle_the_wheels():
    c, out = simulate(lambda t: (0. if t < 1 else 15.) + 1.2*math.sin(6*math.pi*t), seconds=10.)
    assert wheel_starts(out) == 1 and abs(out[-1][3]) < 2.


def test_combo_body_turning_under_a_still_camera_is_not_moving_instead_of_turning():
    trial, rows = combo_following(), Rows()
    trial.rocking = 0.
    trial.turn.wheels.offset = 200                       # wheels turning
    trial.turn._pan(0., 60)                              # pan at +8, unwinding to 0 from 1 s
    trial.turn._pan(1., 0)
    for i in range(40):                                  # camera holds still while the body turns
        t = 1. + i*.05
        rows.move(.01)                                   # counters rise: turning in place
        trial.yaw.last_good = t
        trial._turn_stops(t, rows)
    assert trial.reason is None


def test_combo_body_still_while_counters_rise_still_stops():
    trial, rows = combo_following(), Rows()
    trial.rocking = 0.
    trial.turn.wheels.offset = 200
    for i in range(40):
        t = 1. + i*.05
        rows.move(.01)
        trial.yaw.last_good = t
        trial._turn_stops(t, rows)
    assert trial.reason == "Beni moved instead of turning"
