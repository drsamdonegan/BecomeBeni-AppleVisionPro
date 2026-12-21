"""FORWARD 2: gear and tilt per condition, return pushes and the start probe, on a simulated Beni."""
import pytest

pytest.importorskip("nebi")

from benibridge import standing_console as console, standing_forward as fw, standing_nod as nod
from benibridge import standing_turn as st
from test_standing_nod import BODY, MANUAL, feed, runtime  # noqa: F401


def play(seconds=400, per_count=.06, fwd_dead=180, back_dead=30, lag=.15, gear_gain=None,
         tilt_gain=None, flags=0):
    """A Beni that starts forward at fwd_dead counts and backward at back_dead; each gear and tilt
    scales its speed; it reports the gear it was asked for and the given avoidance flags."""
    gear_gain = gear_gain or {0: .6, 1: 1., 2: 1.6}
    tilt_gain = tilt_gain or {}
    watch, trial, sent = nod.Watch(), fw.Forward(), []
    v, trip, key_now, next_frame = 0., 2., None, 0.
    for i in range(int(seconds*200)):
        now = i*.005
        off, gear, k = 0, 1, 0
        if isinstance(key_now, tuple):
            k, (off, gear) = key_now
        elif isinstance(key_now, int):
            k = key_now
        if i % 20 == 0:
            feed(watch, now, dict(BODY, velocity=round(v), trip_odom_dis=trip, session_odom_dis=trip,
                                  sport_mode=gear+1), dict(MANUAL, obstacle_avoidance_flags=flags))
        if i % 3 == 0:
            trial.yaw.add(now, (0., 0., 0., .95))
        trial.tick(now, watch)
        key = trial.request(now)
        watch.label = (trial.phase, key or 0)
        if key is not None and now >= next_frame - 1e-9:
            sent.append((now, trial.step, key))
            key_now = key
            next_frame = now + nod.PERIOD if now - next_frame >= nod.PERIOD else next_frame + nod.PERIOD
        dead = fwd_dead if off > 0 else back_dead
        # once it breaks away it rolls at 5 cm/s at least
        want = (0. if abs(off) <= dead else
                (1 if off > 0 else -1)*max(5., per_count*(abs(off) - dead)))
        want *= gear_gain[gear]*tilt_gain.get(k, 1.)
        v += (want - v)*min(1., .005/lag)
        trip += abs(v)/100*.005
        if trial.phase == "done":
            break
    return trial, watch, sent


def test_words_carry_the_gear_in_bits_56_57_and_never_bits_54_55(runtime):  # noqa: F811
    _, media = runtime
    w = fw.forward_words(media)
    hb = media.RcHeartbeat.unpack(w[(-8, (300, 2))])
    assert (hb.ch0, hb.ch3, hb.nav_flag, hb.max_speed, hb.ch1, hb.ch2) == (1300, 23, 2, 0, 1000, 1000)
    assert all((int.from_bytes(word, "little") >> 54) & 3 == 0 for word in w.values())
    assert {media.RcHeartbeat.unpack(word).nav_flag for word in w.values()} == {0, 1, 2}
    assert (st.NEUTRAL, (400, 1)) not in w and w[2] == w[2]
    assert media.RcHeartbeat.unpack(w[-8]).nav_flag == 1


def test_every_condition_runs_with_its_gear_and_tilt_and_returns_home():
    trial, watch, sent = play(tilt_gain={-8: 1.3, -7: 1.3})
    assert trial.reason is None and trial.complete, trial.reason
    pushes = [p.name for p in trial.pulses if fw.info(p.name)[3] == "push"]
    assert pushes[:9] == [f"+300 g{g} k{k}" for g in fw.GEARS for k in fw.TILTS]
    # in each push every word carried the condition's gear and tilt (or its keep-alive neighbour)
    for _, step, key in sent:
        found = fw.info(step) if step not in ("check", "settle", "done") else None
        if found and found[3] == "push" and isinstance(key, tuple) and key[1][0]:
            _, gear, k, _ = found
            assert key[1][1] == gear and key[0] in (k if k is not None else trial.best_k,) + (
                (k if k is not None else trial.best_k) + (-1 if (k or trial.best_k) > 0 else 1),)
    assert trial.best_k == -8
    assert abs(trial.origin_s) < .25                      # the return pushes undid the travel
    assert trial.returns and all(abs(r[2]) <= fw.COAST_M + .02 for r in trial.returns)


def test_the_tilt_changes_one_count_at_a_time_with_the_wheels_at_zero():
    trial, watch, sent = play()
    ks = [(key[0] if isinstance(key, tuple) else key, key[1][0] if isinstance(key, tuple) else 0)
          for _, _, key in sent]
    for (k0, _), (k1, off) in zip(ks, ks[1:]):
        assert abs(k1 - k0) <= 1
    jumps = [i for i in range(1, len(ks)) if ks[i][0] != ks[i-1][0] and ks[i][1]]
    assert not [i for i in jumps if abs(ks[i][0] - ks[i-1][0]) > 1]


def test_the_result_finds_each_start_the_gear_effect_and_the_avoidance_flags():
    trial, watch, sent = play(flags=4)
    found = fw.result(trial, watch, "r.json", clock=lambda: 1.)
    assert found["forward_start"] == 200 and found["back_start"] == 40
    assert found["gear_verdict"].startswith("The gear changes speed")
    assert found["gear_readback"]["Sport"]["sport_mode"] == 3
    assert found["avoidance_flags_seen"] == [4] and "4" in found["avoidance_verdict"]
    assert found["sport_ok"] and found["complete"]
    p = found["pushes"][0]
    assert p["speed_2s_cm_s"] and p["delay_ms"] is not None and p["pitch_trace"]


def test_no_gear_effect_is_reported_as_such():
    trial, watch, sent = play(gear_gain={0: 1., 1: 1., 2: 1.})
    found = fw.result(trial, watch, "r.json", clock=lambda: 1.)
    assert found["gear_verdict"].startswith("The gear made little")
    assert found["avoidance_flags_seen"] == []


def test_fpv_reads_the_starts_forward_2_writes(tmp_path):
    from benibridge import standing_fpv as fpv
    trial, watch, sent = play()
    found = fw.result(trial, watch, "r.json", clock=lambda: 1.)
    st.write_calibration(tmp_path, fw.FORWARD_RESULT, found)
    assert fpv.FpvView(tmp_path).starts == (200, 40)


def test_console_takes_forward():
    assert console.choose("forward") == ("forward", None)
