"""DRIVE with synthetic clocks, a simulated Beni that rolls, steady pictures and no network."""
import pytest

pytest.importorskip("nebi")

from benibridge import standing_drive as sd, standing_nod as nod, standing_turn as st
from test_standing_nod import BODY, MANUAL, feed, runtime  # noqa: F401


def play(per_count=.12, lag=.15, seconds=90, dead=20, quality=lambda t: .95, creep=lambda t, s: 0., yaw=lambda t: 0., sizes=None, blocked=0):
    """Beni's speed follows per_count cm/s per ch0 count with a first-order lag."""
    watch, trial, sent = nod.Watch(), sd.Drive(sizes), []
    v, trip, word, next_frame, shown = 0., 2.25, None, 0., 0.
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now, dict(BODY, velocity=round(v), trip_odom_dis=trip, session_odom_dis=trip), MANUAL)
        if i % 3 == 0:
            y = yaw(now)
            trial.yaw.add(now, (-(y - shown)*st.PX_PER_DEG, 0., 0., quality(now)))
            shown = y
        trial.tick(now, watch)
        key = trial.request(now)
        watch.label = (trial.phase, key or 0)
        if key is not None and now >= next_frame - 1e-9:
            sent.append((now, trial.step, key))
            word = key
            next_frame = now + nod.PERIOD if now - next_frame >= nod.PERIOD else next_frame + nod.PERIOD
        off = word[1] if word else 0
        want = per_count*(off - dead if off > dead else off + dead if off < -dead else 0)
        if blocked and off and (off > 0) == (blocked > 0):
            want = 0.                                     # Beni refuses this direction
        v += (want + creep(now, trial.step) - v)*min(1., .005/lag)
        trip += abs(v)/100*.005
        if trial.phase == "done":
            break
    return trial, watch, sent


def test_allowlist_moves_only_ch0(runtime):  # noqa: F811
    _, media = runtime
    frames = st.turn_words(media, 0, sd.SIZES, allow_drive=True)
    for key, raw in frames.items():
        if isinstance(key, tuple):
            hb = media.RcHeartbeat.unpack(raw)
            assert hb.ch1 == 1000 and hb.ch2 == 1000 and hb.ch0 == 1000 + key[1]
            assert hb.max_speed == 0 and key[1] in (0,) + sd.SIZES + tuple(-a for a in sd.SIZES)
    with pytest.raises(nod.Stop):
        st.turn_words(media, 0, sd.SIZES)                 # ch0 only when DRIVE asks


def test_gentle_beni_runs_every_pulse_and_calibrates():
    trial, watch, sent = play()                           # 0.12 cm/s a count beyond 20: 36 cm/s at 320
    assert trial.complete and trial.reason is None and trial.finished_early is None
    assert [p.name for p in trial.pulses] == [f"{s}{a}" for a in sd.SIZES for s in "-+"]
    assert not watch.travel_stop and watch.speed_limit == sd.TRAVELLING_CM_S
    table = sd.drive_table(trial, watch)
    cal = sd.calibrate(trial, table, "r.json", clock=lambda: 1.)
    assert cal["complete"] and cal["forward_sign"] == 1 and cal["dead_zone_counts"] in (40, 80)
    assert cal["usable"] and cal["largest_clean_offset"] == 320 and cal["slowest_cm_s"] > 0
    assert cal["cm_s_per_count"] == pytest.approx(.12, rel=.1) and cal["pulse_s"] == 1.
    assert cal["fit_dead_counts"] == pytest.approx(20, abs=5)
    big = next(r for r in table if r["pulse"] == "+320")
    assert big["steady_cm_s"] == pytest.approx(36, abs=2) and .2 < big["moved_m"] < .45
    assert sent[-1][2] == (0, 0)


def test_no_size_predicted_beyond_45_cm_s_is_sent():
    trial, _, sent = play(per_count=.2)                   # 160 counts: 28 cm/s; 240 would be 44; 320: 60
    assert trial.finished_early and "predicted" in trial.finished_early
    assert 320 not in {abs(key[1]) for _, _, key in sent}


def test_a_lost_picture_is_a_note_not_a_stop():
    blur = lambda t: .1 if 20 < t < 23 else .95           # noqa: E731  blurred while driving
    trial, watch, _ = play(sizes=(40, 80, 120), seconds=50, quality=blur)
    assert trial.reason is None and any(getattr(p, "blind", False) for p in trial.pulses)
    assert len(trial.pulses) == 6


def test_a_big_push_ends_before_the_next_pulse():
    trial, _, _ = play(per_count=1.5)                     # +40: 60 cm/s, beyond the 50 cm/s gate
    why = trial.finished_early or trial.reason or ""
    assert "cm/s" in why or "moved" in why or "travelling" in why   # the 30 cm/s standing stop may come first
    assert len(trial.pulses) < 2*len(sd.SIZES)


def test_one_pulse_over_30_cm_stops():
    trial, _, _ = play(per_count=1., sizes=(120,), lag=.05)   # 120 cm/s... speed stop first
    assert trial.reason and ("Speed" in trial.reason or "moved" in trial.reason)


def test_still_rolling_after_centring_finishes():
    trial, _, _ = play(creep=lambda t, s: 7. if s == "rest +40" else 0.)
    assert trial.finished_early and "still moving" in trial.finished_early


def test_net_yaw_over_10_degrees_stops():
    trial, _, _ = play(yaw=lambda t: max(0., (t - 12)*3))
    assert trial.reason and "Turned" in trial.reason


def test_net_travel_over_half_a_metre_stops():
    trial, _, _ = play(creep=lambda t, s: 15. if s not in ("check", "camera on") else 0.)
    assert trial.reason or trial.finished_early


def test_forward_blocked_skips_backward_and_ends_at_240_with_backward_only():
    trial, watch, sent = play(blocked=1, seconds=90)
    names = [p.name for p in trial.pulses]
    assert names[:2] == ["-40", "+40"] and "-160" in trial.skipped and "-160" not in names
    assert "+240" in names and "forward (+ch0) did not move up to 240" in trial.finished_early
    assert abs(trial.origin_s) < .2                       # net travel did not run away backwards
    cal = sd.calibrate(trial, sd.drive_table(trial, watch), "r.json", clock=lambda: 1.)
    assert cal["forward_sign"] == 1 and cal["directions"]["forward"] == "not moving"
    assert cal["directions"]["backward"] == "moved, not clean twice" and not cal["usable"]


def test_the_21_25_run_reads_forward_plus_one_with_forward_not_moving():
    rows = [("+40", -5), ("-40", -12.), ("+80", 0), ("-80", -9.), ("+120", -1), ("-120", -16),
            ("+160", 0), ("-160", -19.)]
    table = [dict(pulse=n, offset=int(n), moved_m=-.1 if n[0] == "-" else -.03, peak_speed_cm_s=-9,
                  residual_cm_s=0, steady_cm_s=v, delay_ms=400, stopping_m=.05) for n, v in rows]

    class T:
        noise, complete, reason, finished_early, skipped = 8, False, None, None, []
    cal = sd.calibrate(T(), table, "r.json", clock=lambda: 1.)
    assert cal["forward_sign"] == 1                       # -ch0 read negative: backward
    assert cal["directions"] == {"forward": "not moving", "backward": "moving"}
    assert cal["usable"] and cal["moving_stick"] == [-1] and cal["largest_clean_offset"] == 160
