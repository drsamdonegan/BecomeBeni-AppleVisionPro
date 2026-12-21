import json
import math

import pytest

from benibridge import standing_turn as st, standing_turnrate as tr
from test_standing_nod import runtime  # noqa: F401
from test_standing_turn import play


def wheels(per=.1, dead=30, tau=.12, cap=None):
    """Beni on ch1: rate per*(|off|-dead), first order with time constant tau."""
    state = dict(rate=0.)

    def beni(true, off, dt):
        want = math.copysign(max(0., abs(off) - dead)*per, off) if off else 0.
        if cap:
            want = max(-cap, min(cap, want))
        state["rate"] += (want - state["rate"])*dt/tau
        return true + state["rate"]*dt
    return beni


def test_a_steady_beni_runs_every_size_up_to_the_75_deg_s_gate():
    trial, _, sent = play(channel=1, seconds=90, make=tr.TurnRate, beni=wheels(per=.08))
    names = [p.name for p in trial.pulses]
    assert names[:2] == ["+40", "-40"] and trial.reason is None
    peaks = {p.name: abs(p.peak_rate) for p in trial.pulses if hasattr(p, "peak_rate")}
    assert max(peaks.values()) <= tr.RATE_STOP
    assert all(abs(key[1]) in (0,) + tr.SIZES + tr.LONG_SIZES for _, _, key in sent)
    assert "+400 long" in names
    cal = tr.calibrate(trial, [], "r.json")
    assert cal["usable"] and cal["sign"] == 1 and cal["verified_cap"] >= 400
    assert all(b[1] >= a[1] for a, b in zip(cal["curve"], cal["curve"][1:]))
    assert 20 <= cal["dead_zone_counts"] <= 45


def test_no_size_predicted_above_90_or_after_one_past_75_is_sent():
    trial, _, sent = play(channel=1, seconds=90, make=tr.TurnRate, beni=wheels(per=.2))
    sizes = {abs(key[1]) for _, _, key in sent}
    assert 800 not in sizes
    assert trial.finished_early and ("deg/s" in trial.finished_early)
    for p in trial.pulses[:-1]:
        assert abs(p.peak_rate) <= tr.PEAK_GATE or p is trial.pulses[-1] or p is trial.pulses[-2]


def test_a_turn_that_keeps_going_after_centring_ends_the_sizes():
    def slow(true, off, dt, state={"r": 0.}):
        want = .1*max(0, abs(off) - 30)*(1 if off > 0 else -1) if off else 0.
        state["r"] += (want - state["r"])*dt/1.2          # far too slow to settle by 1 s
        return true + state["r"]*dt
    trial, _, sent = play(channel=1, seconds=60, make=tr.TurnRate, beni=slow)
    assert trial.finished_early and "did not stop" in trial.finished_early
    assert max(abs(key[1]) for _, _, key in sent) <= 280


def test_curve_lookup_both_ways():
    curve = [[80, 5.], [160, 13.], [400, 37.]]
    assert tr.rate_at(curve, 30, 20) == 0. and tr.rate_at(curve, 30, 160) == 13.
    assert tr.rate_at(curve, 30, 800) == 37.
    assert tr.counts_for(curve, 30, 13.) == pytest.approx(160)
    assert tr.counts_for(curve, 30, 90.) == 400
    assert tr.counts_for(curve, 30, 2.5) == pytest.approx(55)


def test_load_needs_a_fresh_usable_file(tmp_path):
    assert tr.load(tmp_path) is None
    data = dict(usable=True, curve=[[80, 5.], [160, 13.]], sign=1, verified_cap=160, time=1000.)
    (tmp_path / tr.TURN_CALIBRATION).write_text(json.dumps(data))
    assert tr.load(tmp_path, now=1000. + 3600)["verified_cap"] == 160
    assert tr.load(tmp_path, now=1000. + 30*24*3600)["verified_cap"] == 160   # never expires


def test_the_lasting_store_wins_and_every_good_calibration_lands_there(tmp_path, calibration_store):
    data = dict(usable=True, curve=[[80, 5.], [160, 13.]], sign=1, verified_cap=160, time=1000.)
    st.write_calibration(tmp_path, tr.TURN_CALIBRATION, data)
    assert (calibration_store / tr.TURN_CALIBRATION).is_file()
    (tmp_path / tr.TURN_CALIBRATION).unlink()            # a fresh run copy: still there
    assert tr.load(tmp_path, now=2000.)["verified_cap"] == 160


def test_turn1_words_reach_560_and_stay_on_ch1(runtime):  # noqa: F811
    _, media = runtime
    words = st.turn_words(media, 1, tr.TurnRate().allowed)
    hb = media.RcHeartbeat.unpack(words[(st.NEUTRAL, -560)])
    assert (hb.ch0, hb.ch1, hb.ch2) == (1000, 440, 1000)


def test_a_fast_beni_never_gets_a_long_pulse_that_would_turn_past_the_stop():
    trial, _, sent = play(channel=1, seconds=90, make=tr.TurnRate, beni=wheels(per=.2))
    assert trial.reason is None and "deg in one pulse" in trial.finished_early
    assert all(abs(p.peak_rate)*(tr.LONG_PULSE + tr.LONG_COAST) < 50 for p in trial.pulses)


def blurring(fallback, blur_above=35.):
    """A Beni whose picture has no good match while it turns faster than blur_above deg/s; its
    gimbal heading (tenths, wrapped) follows the true yaw."""
    from test_standing_turn import BODY
    state = dict(true=0., rate=0.)
    base = wheels(per=.1)

    def beni(true, off, dt):
        new = base(true, off, dt)
        state["rate"] = (new - true)/dt
        state["true"] = new
        return new
    body = lambda t, k: dict(BODY, gimbal_angle=int(round(st.wrap(10*state["true"]))))  # noqa: E731
    picture = lambda t, s: abs(state["rate"]) < blur_above                              # noqa: E731
    return play(channel=1, seconds=110, make=lambda: tr.TurnRate(fallback=fallback), beni=beni,
                body=body, picture=picture)


def test_calibrate_turns_through_blur_on_the_gimbal_heading():
    plain, _, _ = blurring(False)
    assert plain.reason is not None or plain.finished_early      # the picture alone gives up
    trial, _, _ = blurring(True)
    assert trial.gimbal_sign == 1 and trial.filled > 0
    assert any(getattr(p, "gimbal_filled", False) for p in trial.pulses)
    assert len(trial.pulses) > len(plain.pulses)
    cal = tr.calibrate(trial, [], "r.json")
    assert cal["usable"] and cal["sign"] == 1


def test_calibrate_runs_turn_1_in_each_gear_then_forward_2(tmp_path):
    from benibridge import standing_console as console
    calls = []
    console.calibrate_run(tmp_path, turn_run=lambda folder, ch, shape, gear, answer: calls.append(
        (ch, shape, gear, answer)), forward=lambda folder: calls.append("FORWARD 2"))
    assert calls == [(1, "TURN1", 1, "CALIBRATE"), (1, "TURN1", 0, "CALIBRATE"),
                     (1, "TURN1", 2, "CALIBRATE"), "FORWARD 2"]
    assert console.choose("calibrate") == ("calibrate", None)
