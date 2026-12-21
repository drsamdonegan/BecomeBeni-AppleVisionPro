"""SILENCE: the Mac goes quiet three times; a simulated Beni either brakes or rolls on."""
import pytest

pytest.importorskip("nebi")

from benibridge import standing_nod as nod, standing_silence as si
from test_standing_nod import BODY, MANUAL, feed


def play(behaviour="brake", react=.12, status_for=9., seconds=120, lag=.15, per_count=.06, dead=180):
    """behaviour 'brake': once nothing arrives for `react` s, Beni brakes to zero.
    'roll': Beni keeps doing what the last word asked until words arrive again.
    status_for: seconds into a silence that Beni still sends status (its send window fills)."""
    sent_bytes = []
    gate = si.Gate(sent_bytes.append)
    watch, trial, sent = nod.Watch(), si.Silence(gate), []
    v, trip, key_now, next_frame = 0., 2., None, 0.
    for i in range(int(seconds*200)):
        now = i*.005
        quiet = gate.closed
        if i % 20 == 0 and not (quiet and now - gate.closed_at > status_for):
            feed(watch, now, dict(BODY, velocity=round(v), trip_odom_dis=trip, session_odom_dis=trip,
                                  sport_mode=2), dict(MANUAL))
        trial.yaw.add(now, (0., 0., 0., .95)) if i % 3 == 0 else None
        trial.tick(now, watch)
        key = trial.request(now)
        watch.label = (trial.phase, key or 0)
        if key is not None and now >= next_frame - 1e-9:
            gate(b"word")
            if not gate.closed:
                sent.append((now, trial.step, key))
                key_now = key
            next_frame = now + nod.PERIOD if now - next_frame >= nod.PERIOD else next_frame + nod.PERIOD
        off = key_now[1][0] if isinstance(key_now, tuple) else 0
        last_word = sent[-1][0] if sent else 0.
        if behaviour == "brake" and gate.closed and now - last_word > react:
            off = 0
        want = 0. if abs(off) <= dead else (1 if off > 0 else -1)*max(5., per_count*(abs(off) - dead))
        v += (want - v)*min(1., .005/lag)
        trip += abs(v)/100*.005
        if trial.phase == "done":
            break
    return trial, watch, sent, gate


def test_three_silences_run_and_nothing_is_sent_while_quiet():
    trial, watch, sent, gate = play()
    assert trial.complete and trial.reason is None, (trial.reason, trial.deferred)
    kinds = [s["kind"] for s in trial.silences]
    assert kinds == ["still", "push", "push"]
    assert gate.dropped > 0 and not gate.closed
    for s in trial.silences:
        assert not [t for t, _, _ in sent if s["closed_at"] <= t < s["opened_at"]]


def test_a_braking_beni_passes_and_the_push_ends_once_stopped():
    trial, watch, sent, gate = play("brake")
    found = si.result(trial, watch, "r.json", clock=lambda: 1.)
    pushes = [x for x in found["silences"] if x["kind"] == "push"]
    assert all(x["stop_ms"] is not None and x["stop_ms"] <= si.LIMIT_MS for x in pushes), pushes
    assert all(x["ended_by"] == "stopped" for x in pushes)
    assert all(x["speed_before_cm_s"] > 5 for x in pushes)
    assert found["passed"] and found["verdict"].startswith("PASS")
    assert found["still_ok"]


def test_a_beni_that_rolls_on_fails_and_the_mac_stops_it_after_the_window():
    trial, watch, sent, gate = play("roll")
    found = si.result(trial, watch, "r.json", clock=lambda: 1.)
    pushes = [x for x in found["silences"] if x["kind"] == "push"]
    assert all(x["ended_by"] == "window" and x["silent_ms"] >= si.WINDOW*1000 - 10 for x in pushes)
    assert not found["passed"] and "FAIL" in found["verdict"]
    # the push was over when the Mac talked again: the first word after each silence is neutral
    for s in trial.silences[1:]:
        after = [key for t, _, key in sent if t >= s["opened_at"]]
        assert after and (after[0][1][0] if isinstance(after[0], tuple) else 0) == 0
    assert trial.complete, trial.reason


def test_status_that_stops_during_a_silence_is_not_a_stop_and_is_not_a_pass():
    trial, watch, sent, gate = play("roll", status_for=.5)
    assert trial.complete and trial.reason is None, trial.reason
    assert trial.deferred                         # late status was seen, and only logged
    found = si.result(trial, watch, "r.json", clock=lambda: 1.)
    assert not found["passed"]


def test_a_stop_still_true_after_the_grace_is_acted_on():
    sent_bytes = []
    trial = si.Silence(si.Gate(sent_bytes.append))
    trial.phase, trial.began, trial.started = trial.plan[2][0], 0., 0.
    trial.gate.close(1.)
    trial.stop(1.1, "Body status missing or late")
    assert trial.phase == trial.plan[2][0] and trial.deferred
    trial.gate.open()
    trial.reopened_at = 2.
    trial.stop(2.7, "Body status missing or late")
    assert trial.phase == "settle"


def test_the_console_takes_silence():
    from benibridge import standing_console as console
    assert console.choose("silence") == ("silence", None)
