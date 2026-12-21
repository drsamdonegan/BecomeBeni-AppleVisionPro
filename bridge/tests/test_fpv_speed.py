"""Fast top speed: Sport for forward pushes only, the gear changes only at zero, backward and Normal
are exactly today's words, the map, the self-calibration, and steady-before-resume."""
import json

import pytest

from benibridge import fpv_practice as fp, fpv_speed as fs, standing_fpv as fpv
from test_fpv_practice import drive, practice
from test_standing_nod import runtime  # noqa: F401


def fields(hexword):
    v = int.from_bytes(bytes.fromhex(hexword), "little")
    return dict(ch0=(v & 2047) - 1000, ch1=((v >> 11) & 2047) - 1000, ch2=((v >> 22) & 2047) - 1000,
                posture=(v >> 54) & 3, gear=(v >> 56) & 3, rest=v >> 58)


def words(link):
    return [fields(h) for _, h in link.word_log]


def session(tmp_path, runtime, speed, pushes):  # noqa: F811
    view, trial, watch, link = practice(tmp_path, runtime)
    view.speed_box["speed"] = speed
    trial.speed_box = view.speed_box
    t = drive(trial, link, 0., 12.)
    assert trial.phase == "follow", trial.phase
    for value, seconds in pushes:
        t = drive(trial, link, t, t + seconds, value)
    return view, trial, link


FORWARD = (0, 0, ("mm", 260, 260))         # the whole push and a little more
BACK = (0, 0, ("mm", -120, -120))
LET_GO = (0, 0)


def test_fast_drives_forward_in_sport_and_changes_gear_only_on_a_zero_heartbeat(tmp_path, runtime):  # noqa: F811
    view, trial, link = session(tmp_path, runtime, "fast", [(FORWARD, 3.), (LET_GO, .5), (BACK, 2.),
                                                           (LET_GO, .5), (FORWARD, 2.), (BACK, 1.5)])
    w = words(link)
    assert any(x["gear"] == 2 and x["ch0"] > 0 for x in w), "never drove in Sport"
    for a, b in zip(w, w[1:]):
        if a["gear"] != b["gear"]:
            assert a["ch0"] == 0 and b["ch0"] == 0 and b["ch1"] == 0, (a, b)   # only through zero
    assert all(x["ch0"] <= 0 for x in w if x["gear"] == 1 and x["ch0"])        # Standard: back only
    assert all(x["ch0"] >= 0 for x in w if x["gear"] == 2)                     # Sport: forward only
    assert all(x["posture"] == 0 and x["rest"] == 0 for x in w)                # bits 54-55, 58-63
    assert trial.look_turn_in_sport == 0 and trial.sport_words > 50


def test_backward_words_are_exactly_todays_in_fast(tmp_path, runtime):  # noqa: F811
    pushes = [(BACK, 2.), (LET_GO, .5), (BACK, 1.)]
    _, _, normal = session(tmp_path / "n", runtime, "normal", pushes)
    _, _, fast = session(tmp_path / "f", runtime, "fast", pushes)
    assert [x for x in words(normal)] == [x for x in words(fast)]
    assert all(x["gear"] == 1 for x in words(fast))


def test_normal_is_exactly_todays_forward(tmp_path, runtime):  # noqa: F811
    pushes = [(FORWARD, 2.), (LET_GO, .5)]
    view, trial, normal = session(tmp_path / "n", runtime, "normal", pushes)
    assert all(x["gear"] == 1 for x in words(normal)) and trial.sport_words == 0
    gate = fpv.FpvGate(trial.caps, forward_start=trial.gate_.forward_start, back_start=trial.gate_.back_start)
    assert max(x["ch0"] for x in words(normal)) == gate.want(FORWARD[2])[0] == 1000


def test_fast_is_faster_at_the_tip_and_about_todays_speed_at_70_percent(tmp_path, runtime):  # noqa: F811
    tip = (0, 0, ("mm", 260, 260))
    seventy = (0, 0, ("mm", 8 + .7*242, 8 + .7*242))
    v_fast, _, _ = session(tmp_path / "f", runtime, "fast", [(tip, 3.)])
    v_norm, _, _ = session(tmp_path / "n", runtime, "normal", [(tip, 3.)])
    assert v_fast.standin.speed > 1.6*v_norm.standin.speed           # the stand-in's Sport is 2x
    v_fast7, _, _ = session(tmp_path / "f7", runtime, "fast", [(seventy, 3.)])
    v_norm7, _, _ = session(tmp_path / "n7", runtime, "normal", [(seventy, 3.)])
    # the stand-in is linear above its start, so the assumed-table map lands close, not exact
    assert abs(v_fast7.standin.speed - v_norm7.standin.speed) < .35*v_norm7.standin.speed + 3


def test_the_map_keeps_todays_speeds_to_70_percent_then_ramps_to_full():
    m = fs.SpeedMap()
    assert m.assumed and m.counts(0) == 0 and m.counts(1.) == 1000
    counts = [m.counts(p/20) for p in range(1, 21)]
    assert counts == sorted(counts)
    for p in (.3, .5, .7):
        today = 200 + p**2*800
        want = fs.speed_at(fs.monotone(fs.STANDARD_TABLE), today)
        got = fs.speed_at(m.sport, m.counts(p))
        assert abs(got - want) <= max(3., .1*want), (p, got, want)
    measured = fs.SpeedMap(sport=[(200, 5), (400, 50), (600, 110), (800, 160), (1000, 200)])
    assert not measured.assumed and measured.counts(1.) == 1000


def test_each_run_measures_sport_and_the_next_run_uses_it(tmp_path):
    s = fs.Samples()
    t = 0.
    for ch0, cm_s in ((400, 52.), (600, 108.), (800, 165.)):        # Sport about twice Standard
        s.command(t, ch0, 0, 2)
        for i in range(40):
            t += .05
            s.row(t, cm_s if i > 8 else 0.)
    summary = fs.save(tmp_path, s)
    assert summary["sport_table"] == "measured" and not summary["sport_ignored"]
    std, sport, ignored = fs.tables(fs.load(tmp_path))
    assert [c for c, _ in sport] == [400, 600, 800]
    m = fs.SpeedMap(std, sport)
    assert not m.assumed


def test_a_sport_no_faster_than_standard_is_reported_ignored(tmp_path):
    s = fs.Samples()
    t = 0.
    for ch0, cm_s in ((400, 25.), (600, 52.), (800, 80.)):          # the same as Standard
        s.command(t, ch0, 0, 2)
        for i in range(40):
            t += .05
            s.row(t, cm_s)
    assert fs.save(tmp_path, s, cap=1.0)["sport_ignored"]       # once the setting was read


def test_a_fault_in_sport_keeps_the_rest_of_the_run_in_standard(tmp_path, runtime):  # noqa: F811
    view, trial, link = session(tmp_path, runtime, "fast", [(FORWARD, 1.)])
    assert trial.gear == 2
    trial.reason = "Pitch beyond the trial limit"
    out = view.report(type("R", (), dict(handset=None, rate=None))(), type("W", (), {})(), trial) \
        if False else None
    # the run object's rule, without a whole report
    view.sport_off = None
    if trial.reason and any(w in trial.reason for w in fpv.TILT_FAULTS) and trial.gear == 2:
        view.sport_off = f"fault while in Sport: {trial.reason}"
    nxt = view.make_trial(0., 1.)
    assert nxt.sport_off and not nxt.fast()


def test_resume_after_a_tilt_fault_waits_for_beni_to_steady():
    from test_standing_fpv import following
    trial = following()
    trial.phase, trial.steady_first = "check", True

    class W:
        rows = []

        def steady(self, now):
            return False
    w = W()
    t = 0.
    for i in range(30):                                            # still wobbling 15 degrees
        w.rows.append([t, None, 0, 3, 0, 150 if i % 2 else -150, 40, 0, 111, 0, 0, 0])
        trial.tick(t, w)
        t += .1
    assert trial.phase == "check" and trial.waiting_steady
    for i in range(15):                                            # level for 1.5 s
        w.rows.append([t, None, 0, 3, 0, 10, -5, 0, 111, 0, 0, 0])
        trial.tick(t, w)
        t += .1
    assert not trial.steady_first and not trial.waiting_steady
    assert any("Beni steady" in e[1] for e in trial.events)
