"""Standing nod with synthetic clocks, a fake Beni and in-memory datagrams only."""
import json
import math
import os
import time

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import paired_runtime, standing_nod as nod
from benibridge.feedback import Feedback, MODE, POWER, ROBOT

BODY = dict(robot_state=3, velocity=0, pitch_angle=-2, roll_angle=-5, gimbal_angle=-337,
            abnormal_flags=0, height=16, trip_odom_dis=2.25, session_odom_dis=.5)
MANUAL = dict(current_mode=1, sub_mode=0, is_locked=0, is_paused=0, ego_active=0,
              sub_mode_state=bytes(14))
POWER_INFO = dict(soc=72, power_bits=1, abnormal_flags=0)
TYPES = Feedback().types


def encode(topic, fields):
    msg = TYPES[topic]()
    for key, val in fields.items():
        setattr(msg.data, key, val)
    return msg.SerializeToString()


@pytest.fixture
def runtime():
    if not paired_runtime.ROOT.exists():
        pytest.skip("optional pinned transport missing")
    return paired_runtime.load()


def test_allowlist_differs_only_in_pitch_and_never_folds_or_drives(runtime):
    _, media = runtime
    frames = nod.words(media)
    assert sorted(frames) == list(range(-nod.STEPS, nod.STEPS+1)) and nod.STEPS <= 16
    for k, raw in frames.items():
        hb = media.RcHeartbeat.unpack(raw)
        assert hb.ch0 == hb.ch1 == hb.ch2 == 1000
        assert hb.ch3 == 31+k and hb.roll == 31 and hb.height == 16
        assert hb.nav_flag == 1 and hb.max_speed == 0
        assert not any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                        hb.jump_mode, hb.third_person_mode, hb.no_liveview))
        hb.ch3 = 31
        assert hb.pack() == frames[0]


def test_wrong_format_blocks_start(runtime, monkeypatch):
    _, media = runtime
    locked = media.idle_locked()
    monkeypatch.setattr(media, "RcHeartbeat", lambda **k: locked)
    with pytest.raises(nod.Stop, match="format"):
        nod.words(media)


def feed(watch, now, body=BODY, mode=MANUAL, power=POWER_INFO):
    for topic, fields in ((ROBOT, body), (MODE, mode), (POWER, power)):
        if fields is not None:
            watch.observe(topic, encode(topic, fields), now)


def play(with_nod, body=lambda t, k: BODY, mode=lambda t: MANUAL, seconds=30, silent_after=None):
    """10 Hz status, 5 ms loop. Returns the trial, watch and every (time, request)."""
    watch, trial, sent = nod.Watch(), nod.Nod(with_nod), []
    k = 0
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0 and (silent_after is None or now < silent_after):
            feed(watch, now, body(now, k), mode(now))
        trial.tick(now, watch)
        request = trial.request(now)
        watch.label = (trial.phase, request or 0)
        if request is not None:
            k = request
            sent.append((now, request))
        if trial.phase == "done":
            break
    return trial, watch, sent


def test_level_only_never_requests_pitch():
    trial, watch, sent = play(False)
    assert trial.complete and trial.reason is None and trial.phase == "done"
    assert {k for _, k in sent} == {0}
    assert sent[0][0] >= 1.5 and 5.9 < sent[-1][0]-sent[0][0] < 6.1
    assert watch.baseline == (-2, -5)


def test_nod_is_bounded_slew_limited_and_ends_level():
    trial, _, sent = play(True)
    assert trial.complete and trial.reason is None
    values = [k for _, k in sent]
    assert max(values) == nod.STEPS and min(values) == -nod.STEPS
    assert all(abs(b-a) <= 1 for a, b in zip(values, values[1:]))
    assert values[0] == 0 and values[-1] == 0
    first = next(t for t, k in sent if k)
    assert first-sent[0][0] >= nod.HOLD
    above = [t for t, k in sent if k > 0]
    below = [t for t, k in sent if k < 0]
    first, second = [t for t in above if t < below[0]], [t for t in above if t > below[-1]]
    assert below[0]-first[-1] >= nod.REST-.01 and second[0]-below[-1] >= nod.REST-.01
    assert all(3.8 < run[-1]-run[0] < 4.0 for run in (first, below, second))
    assert [text for _, text in trial.events][-1] == "sequence finished"


@pytest.mark.parametrize("change,reason", [
    (dict(robot_state=0), "not standing"),
    (dict(abnormal_flags=4), "fault"),
])
def test_nothing_is_sent_unless_standing_level_and_healthy(change, reason):
    trial, _, sent = play(True, body=lambda t, k: dict(BODY, **change))
    assert sent == [] and not trial.complete and reason in trial.reason


def test_takeover_does_not_wait_for_beni_to_stop_nodding_by_itself():
    import math
    trial, watch, sent = play(True, body=lambda t, k: dict(
        BODY, pitch_angle=int(85*math.sin(t*1.26)) if t < 1.5 else -2))
    assert trial.complete and sent[0][0] < 1.7 and abs(watch.baseline[0]) <= 20


@pytest.mark.parametrize("field", ["is_locked", "is_paused"])
def test_wrong_mode_blocks_start(field):
    trial, _, sent = play(True, mode=lambda t: dict(MANUAL, **{field: 1}))
    assert sent == [] and field in trial.reason


def test_level_only_tolerates_autonomous_interaction_and_reports_it():
    trial, watch, sent = play(False, mode=lambda t: dict(MANUAL, ego_active=1))
    assert trial.complete and {k for _, k in sent} == {0}
    report = nod.analyse(watch, trial, False)
    assert report["autonomous_interaction"] == dict(at_start=1, at_end=1)
    assert report["mode_changes"]["rows"] == [[0, "check", 1, 0, 0, 0, 1, 0]]


def test_nod_runs_with_ambient_autonomous_interaction_on():
    trial, watch, sent = play(True, mode=lambda t: dict(MANUAL, ego_active=1))
    assert trial.complete and max(k for _, k in sent) == nod.STEPS
    assert nod.analyse(watch, trial, True)["autonomous_interaction"] == dict(at_start=1, at_end=1)


def test_other_autonomous_state_during_a_request_goes_level():
    trial, _, sent = play(True, mode=lambda t: dict(MANUAL, ego_active=2*int(t >= 8.4)))
    assert "autonomous interaction" in trial.reason
    assert [t for t, k in sent if k][-1] < 8.45 and not [k for _, k in sent if k < 0]


def test_balance_rocking_on_the_distance_counter_does_not_stop_the_nod():
    trial, _, sent = play(True, body=lambda t, k: dict(BODY, trip_odom_dis=2.25+.058*t))
    assert trial.complete


def test_unknown_autonomous_state_blocks_start():
    trial, _, sent = play(False, mode=lambda t: {k: v for k, v in MANUAL.items() if k != "ego_active"})
    assert sent == [] and "autonomous interaction" in trial.reason


def test_camera_follow_steering_blocks_start():
    trial, _, sent = play(True, mode=lambda t: dict(MANUAL, sub_mode_state=bytes([1])+bytes(13)))
    assert sent == [] and "manual_state_byte0" in trial.reason


def fault_case(body=lambda t, k: BODY, **kw):
    trial, _, sent = play(True, body=body, **kw)
    assert not trial.complete and trial.phase == "done"
    return trial, sent


@pytest.mark.parametrize("body,reason", [
    (lambda t, k: dict(BODY, robot_state=3 if t < 8.4 else 0), "not standing"),
    (lambda t, k: dict(BODY, pitch_angle=-2 if t < 8.4 else 255), "Pitch beyond"),
    (lambda t, k: dict(BODY, roll_angle=-5 if t < 8.4 else 90), "Roll changed"),
    (lambda t, k: dict(BODY, velocity=0 if t < 8.4 else 35), "travelling"),
    (lambda t, k: dict(BODY, trip_odom_dis=2.25 if t < 8.4 else 3.6), "off its marks"),
    (lambda t, k: dict(BODY, abnormal_flags=0 if t < 8.4 else 1), "fault"),
])
def test_a_fault_during_a_request_goes_level_then_lets_go(body, reason):
    trial, sent = fault_case(body)
    assert reason in trial.reason
    active = [t for t, k in sent if k]
    assert active and 8.39 <= active[-1] < 8.75
    tail = [(t, k) for t, k in sent if t > active[-1]]
    assert {k for _, k in tail} == {0} and .9 < tail[-1][0]-tail[0][0] < 1.1
    assert not [k for _, k in sent if k < 0]


def test_balancing_speed_noise_does_not_stop_the_trial():
    trial, _, _ = play(True, body=lambda t, k: dict(BODY, velocity=(-13, 8, 13, -8)[int(t*10) % 4]))
    assert trial.complete


def test_lost_status_goes_level_within_half_a_second():
    trial, _, sent = play(True, silent_after=8.4)
    assert "missing or late" in trial.reason
    active = [t for t, k in sent if k]
    assert active[-1] < 8.3+.4+.02


def test_operator_stop_goes_level():
    watch, trial = nod.Watch(), nod.Nod(True)
    for i in range(3000):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now)
        trial.tick(now, watch)
        if now > 7.6 and trial.request(now):
            trial.stop(now, "Stopped in Terminal")
            assert trial.request(now) == 0 and trial.phase == "settle"
            trial.stop(now+.1, "again")
            assert trial.reason == "Stopped in Terminal"
            return
    pytest.fail("no request seen")


@pytest.mark.parametrize("mode", ["level", "nod", "ignored"])
def test_fake_robot_real_transport(monkeypatch, runtime, mode):
    now = 0.
    monkeypatch.setattr("time.monotonic", lambda: now)
    monkeypatch.setattr("time.sleep", lambda _: None)
    transport, media = runtime
    to_app, to_device, frames, topics = [], [], [], []
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    watch, trial = nod.Watch(), nod.Nod(mode != "level")
    link = nod.StandingLink(to_device.append, (private, pair_id, dev.public_key().public_bytes_raw()),
                            watch, transport, media)
    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)
    observe = device._sample
    device._sample = lambda topic, payload: (topics.append(topic), observe(topic, payload))
    device.ucp.on_hb = lambda raw: frames.append((now, raw)) if len(raw) == 8 else None
    allowed = {raw: k for k, raw in link.frames.items()}

    def exchange():
        for _ in range(35):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                link.receive(to_app.pop(0), now)
        pytest.fail("session did not settle")

    exchange()
    assert link.ready and not frames
    for i in range(6000):
        now = i*.005
        if i % 20 == 0:
            late = [allowed[raw] for t, raw in frames if now-t >= .1]
            k = late[-1] if late and mode == "nod" else 0
            for topic, fields in ((ROBOT, dict(BODY, pitch_angle=-2+4*k, velocity=(3, -4)[i//20 % 2])),
                                  (MODE, MANUAL), (POWER, POWER_INFO)):
                device._put(topic, transport.env_sealed(
                    device.chan.seal(encode(topic, fields), topic=transport.aad_suffix(topic))))
            exchange()
        link.update(trial, now)
        assert link.core.ucp.hb_payload is None
        exchange()
        if trial.phase == "done":
            break
    link.close()
    exchange()
    assert trial.complete and trial.reason is None
    assert all(raw in allowed for _, raw in frames)
    assert set(topics) <= {transport.TOPIC_SEC_APP}
    values = [allowed[raw] for _, raw in frames]
    assert sum(link.sent.values()) == len(frames) and values[-5:] == [0]*5
    gaps = [b-a for (a, _), (b, _) in zip(frames, frames[1:-5])]
    assert max(gaps) <= .0251
    report = nod.analyse(watch, trial, mode != "level")
    json.dumps(report, allow_nan=False)
    assert report["level_pitch_deg"] == -.2
    if mode == "level":
        assert set(values) == {0} and "pitch_change_deg" not in report
    else:
        assert max(values) == nod.STEPS and min(values) == -nod.STEPS
        if mode == "nod":
            assert report["pitch_change_deg"] == {"above": 6.4, "below": -6.4, "above again": 6.4}
            assert "followed both requests" in report["finding"]
            assert report["level_after_deg"] == -.2
        else:
            assert report["finding"].startswith("Reported pitch did not follow the requests.")
    assert report["travel"]["trip"] == dict(net_mm=0., range_mm=0.)


def test_requests_and_publications_are_disabled(runtime):
    transport, media = runtime
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    link = nod.StandingLink(lambda _: None, (private, os.urandom(16), dev.public_key().public_bytes_raw()),
                            nod.Watch(), transport, media)
    with pytest.raises(nod.Stop):
        link.core.request("/cmd/vt/status", b"")
    with pytest.raises(nod.Stop):
        link.core.put_plain("app/x", b"")
    with pytest.raises(nod.Stop, match="control state"):
        link._send(0)
    assert not link.sent


def test_nod_needs_a_recent_completed_level_run(tmp_path):
    assert not nod.recent_level(tmp_path)
    (tmp_path/"Beni-nod-level-1.json").write_text(json.dumps(dict(complete=False)))
    (tmp_path/"Beni-nod-2.json").write_text(json.dumps(dict(complete=True)))
    (tmp_path/"Beni-nod-level-bad.json").write_text("{")
    assert not nod.recent_level(tmp_path)
    good = tmp_path/"Beni-nod-level-3.json"
    good.write_text(json.dumps(dict(complete=True)))
    assert nod.recent_level(tmp_path)
    assert not nod.recent_level(tmp_path, now=time.time()+7300)


def test_run_refuses_nod_without_level_and_cancels_on_anything_else(monkeypatch, tmp_path):
    monkeypatch.setattr(nod.pilot, "beni_address", lambda *a: pytest.fail("no session expected"))
    for answer, text in (("nod", "Run LEVEL first"), ("", "Cancelled"), ("yes", "Cancelled")):
        monkeypatch.setattr("builtins.input", lambda prompt: answer)
        with pytest.raises(nod.Stop, match=text):
            nod.run(tmp_path)
    assert not list(tmp_path.iterdir())


def play_centre(body=lambda t, k: BODY, mode=lambda t: MANUAL, seconds=40):
    watch, trial, sent = nod.Watch(), nod.Centre(), []
    k = 0
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now, body(now, k), mode(now))
        trial.tick(now, watch)
        request = trial.request(now)
        watch.label = (trial.phase, request or 0)
        if request is not None:
            k = request
            sent.append((now, request))
        if trial.phase == "done":
            break
    return trial, watch, sent


def test_centre_steps_one_count_at_a_time_and_ends_level():
    trial, _, sent = play_centre()
    assert trial.complete and trial.reason is None
    values = [k for _, k in sent]
    assert values[0] == 0 and values[-1] == 0
    assert set(values) == set(range(nod.SWEEP+1)) and nod.SWEEP < nod.STEPS
    assert all(abs(b-a) <= 1 for a, b in zip(values, values[1:]))
    changes = [t for (t, a), (_, b) in zip(sent, sent[1:]) if a != b]
    assert all(b-a >= nod.RAMP-.006 for a, b in zip(changes, changes[1:]))
    start = sent[0][0]
    first = next(t for t, k in sent if k)
    assert abs(first-start-nod.SWEEP_HOLD) < .01
    top = next(t for t, k in sent if k == nod.SWEEP)
    for k in range(1, nod.SWEEP):
        held = [t for t, v in sent if v == k and t < top]
        assert abs(held[-1]-held[0]-nod.SWEEP_DWELL) < .02
    assert abs(max(t for t, k in sent if k == nod.SWEEP)-top-nod.SWEEP_DWELL) < .02
    total = sent[-1][0]-start
    expect = nod.SWEEP_HOLD + nod.SWEEP*nod.SWEEP_DWELL + nod.SWEEP*nod.RAMP + nod.SETTLE
    assert abs(total-expect) < .05


def test_centre_report_groups_each_step():
    # Pitch follows -0.4 degrees per count, and the flag drops to 0 from the third step.
    body = lambda t, k: dict(BODY, pitch_angle=-2-4*k, height=100+k)
    mode = lambda t: dict(MANUAL, ego_active=1 if t < 10.5 else 0)
    trial, watch, _ = play_centre(body, mode)
    steps = nod.steps(watch, trial)
    assert [s["request"] for s in steps] == list(range(1, nod.SWEEP+1))
    for s in steps:
        k = s["request"]
        assert s["pitch_deg"]["median"] == pytest.approx((-2-4*k)/10, abs=.41)
        assert 2.9 <= s["held_s"] <= 3.05 and s["readings"] >= 25
        assert s["height"]["max"] <= 100+k
    assert steps[0]["ego_active"] == [1]
    assert 0 in steps[-1]["ego_active"] and 1 not in steps[-1]["ego_active"]
    assert any(s["ego_active"] == [0, 1] for s in steps)


def test_centre_stops_like_nod_and_goes_level():
    trial, _, sent = play_centre(body=lambda t, k: dict(BODY, abnormal_flags=4 if t > 8 else 0))
    assert not trial.complete and "fault" in trial.reason
    assert sent[-1][1] == 0 and max(k for _, k in sent) < nod.SWEEP


def test_run_accepts_centre_without_a_level_run(monkeypatch, tmp_path):
    seen = {}
    monkeypatch.setattr("builtins.input", lambda prompt: "centre")
    def stop(*a, **k):
        seen["reached"] = True
        raise nod.Stop("no hotspot")
    monkeypatch.setattr(nod.pilot, "beni_address", stop)
    with pytest.raises(nod.Stop, match="no hotspot"):
        nod.run(tmp_path)
    assert seen["reached"]


def test_start_proceeds_while_beni_leans_and_rocks_by_itself():
    import math
    lean = lambda t, k: dict(BODY, pitch_angle=-140+int(35*math.sin(t*5.2)) if t < 3 else -2)
    trial, watch, sent = play(True, body=lean)
    assert trial.complete and trial.reason is None and sent[0][0] < 1.7
    assert watch.takeover == sent[0][0] and watch.takeover_pitch < -100
    assert abs(watch.baseline[0]) <= 20
    report = nod.analyse(watch, trial, True)
    assert report["takeover"]["pitch_deg"] < -10 and report["takeover"]["grace_s"] == nod.TAKEOVER_GRACE
    assert report["takeover"]["pitch_after_grace_deg"] == -.2


def test_pitch_still_beyond_the_limit_after_the_grace_goes_level_then_lets_go():
    trial, watch, sent = play(True, body=lambda t, k: dict(BODY, pitch_angle=-280))
    assert trial.reason == "Pitch beyond the trial limit" and not trial.complete
    stop = next(t for t, text in ((e[0]/1000, e[1]) for e in trial.events) if text.startswith("stopped"))
    assert nod.TAKEOVER_GRACE <= stop - watch.takeover < nod.TAKEOVER_GRACE + .02
    assert {k for _, k in sent} == {0} and sent[-1][1] == 0
    assert sent[-1][0] - stop >= nod.SETTLE - .01


def test_a_large_pitch_later_in_the_hold_still_stops():
    trial, watch, sent = play(True, body=lambda t, k: dict(BODY, pitch_angle=300 if t > 6.5 else -2))
    assert trial.reason == "Pitch beyond the trial limit" and not trial.complete
    assert sent[-1][1] == 0


def test_other_stops_still_block_the_start_while_leaning():
    for change, reason in ((dict(robot_state=0), "not standing"), (dict(abnormal_flags=4), "fault")):
        trial, _, sent = play(True, body=lambda t, k: dict(BODY, pitch_angle=-160, **change))
        assert sent == [] and reason in trial.reason


def play_range(body=lambda t, k: BODY, mode=lambda t: MANUAL, seconds=70):
    watch, trial, sent = nod.Watch(), nod.Range(), []
    k = 0
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now, body(now, k), mode(now))
        trial.tick(now, watch)
        request = trial.request(now)
        watch.label = (trial.phase, request or 0)
        if request is not None:
            k = request
            sent.append((now, request))
        if trial.phase == "done":
            break
    return trial, watch, sent


def saturating(t, k):
    """Camera tilts 0.37 deg a count from k=4, no further than 8 deg up or 9 deg down."""
    return dict(BODY, pitch_angle=max(-80, min(90, round(-3.7*(k-4)))))


def test_range_steps_straight_through_every_count_with_keep_alive_and_ends_level():
    trial, _, sent = play_range(saturating)
    assert trial.complete and trial.reason is None
    values = [k for _, k in sent]
    assert values[-1] == 0 and max(values) == 31 and min(values) == -31
    assert all(-nod.RANGE_STEPS <= k <= nod.RANGE_STEPS for k in values)
    plan = [k for _, k, _ in trial.plan]
    assert plan == [4, *nod.RANGE_UP, 4, *nod.RANGE_DOWN, 4]
    # Straight steps: the first change into each step is the whole difference.
    jumps = [b-a for (_, a), (_, b) in zip(sent, sent[1:]) if abs(b-a) > 1]
    assert 27 in [-j for j in jumps] and 35 in jumps    # 31 -> 4 and -31 -> 4
    # Keep-alive: within a step the count changes at least every RANGE_DITHER s, by one count.
    for name, base, _ in trial.plan:
        start = trial.starts[name]
        inside = [(t, k) for t, k in sent if start <= t < start+nod.RANGE_HOLD-.01]
        assert {k for _, k in inside} <= {base, base-1 if base > 0 else base+1 if base < 0 else -1}
        changes = [start] + [t for (t, a), (_, b) in zip(inside, inside[1:]) if a != b]
        assert max(b-a for a, b in zip(changes, changes[1:])) <= nod.RANGE_DITHER + .01
    # The end returns to 0 one count per RAMP from 4, then SETTLE of 0.
    tail = [(t, k) for t, k in sent if t >= trial.starts["r4 end"]+nod.RANGE_HOLD]
    steps = [t for (t, a), (_, b) in zip(tail, tail[1:]) if a != b]
    assert all(b-a >= nod.RAMP-1e-9 for a, b in zip(steps, steps[1:]))
    zero = [t for t, k in tail if k == 0]
    assert zero[-1]-zero[0] >= nod.SETTLE-.01


def test_range_stop_returns_to_level_one_count_per_ramp():
    trial, _, sent = play_range(lambda t, k: dict(saturating(t, k), abnormal_flags=4 if t > 18 else 0))
    assert not trial.complete and "fault" in trial.reason
    stop = next(e[0]/1000 for e in trial.events if e[1].startswith("stopped"))
    after = [k for t, k in sent if t > stop]
    assert after[-1] == 0 and all(abs(b-a) <= 1 for a, b in zip(after, after[1:]))
    level = [t for t, k in sent if k == 0 and t > stop]
    assert level and level[-1]-level[0] >= nod.SETTLE-.02


def test_range_report_measures_steady_tilt_timing_and_saturation():
    # First-order body: 63% of a step in about 0.2 s, saturating at 13 up and 12 down.
    state = {"p": 0., "t": 0.}
    def body(t, k):
        goal = saturating(t, k)["pitch_angle"]
        dt = t-state["t"]
        state["p"] += (goal-state["p"])*(1-math.exp(-dt/.2))
        state["t"] = t
        return dict(BODY, pitch_angle=round(state["p"]))
    trial, watch, _ = play_range(body)
    table = nod.range_steps(watch, trial)
    assert [s["request"] for s in table] == [k for _, k, _ in trial.plan]
    by = {s["step"]: s for s in table}
    assert by["r12"]["pitch_deg"]["median"] == pytest.approx(-3.0, abs=.45)
    assert by["r31"]["pitch_deg"]["median"] == pytest.approx(-8.0, abs=.3)
    assert by["r-31"]["pitch_deg"]["median"] == pytest.approx(9.0, abs=.3)
    assert .1 <= by["r12"]["t63_s"] <= .45 and by["r12"]["t90_s"] > by["r12"]["t63_s"]
    assert by["r12"]["overshoot_deg"] < .5 and by["r12"]["ego_share"] == 0.0
    assert set(by["r12"]["pitch_after_s"]) == {"0.1", "0.2", "0.3", "0.5", "1.0"}
    fit = nod.range_fit(table)
    assert fit["up"]["saturates_at"] in (24, 28) and fit["down"]["saturates_at"] in (-20, -24)
    assert fit["up"]["largest_tilt_deg"] == pytest.approx(8, abs=.5)
    assert -.37 < fit["up"]["deg_per_count"] < -.15 and -.37 < fit["down"]["deg_per_count"] < -.15
    json.dumps(dict(steps=table, fit=fit), allow_nan=False)
    nod.print_range(dict(range_steps=table, range_fit=fit))


def test_range_words_cover_the_whole_channel(runtime):
    frames = nod.words(runtime[1], nod.RANGE_STEPS)
    assert sorted(frames) == list(range(-31, 32)) and len(set(frames.values())) == 63


def test_run_accepts_range_without_a_level_run(monkeypatch, tmp_path):
    seen = {}
    monkeypatch.setattr("builtins.input", lambda prompt: "range")
    def stop(*a, **k):
        seen["reached"] = True
        raise nod.Stop("no hotspot")
    monkeypatch.setattr(nod.pilot, "beni_address", stop)
    with pytest.raises(nod.Stop, match="no hotspot"):
        nod.run(tmp_path)
    assert seen["reached"]


def test_watch_logs_the_gear_readback_avoidance_flags_and_faults_but_never_stops_on_them():
    watch = nod.Watch()
    body = dict(BODY, sport_mode=2)
    mode = dict(MANUAL, obstacle_avoidance_flags=5)
    feed(watch, 0., body, mode)
    feed(watch, .1, dict(BODY, sport_mode=3), mode)
    from nebi.catalog.registry import CATALOG
    kind = CATALOG.get_proto_class("/status/hms/event_broadcast")
    msg = kind()
    target = msg.data if hasattr(msg, "data") else msg
    target.fault_code = 0xF0080007
    target.instance_id = 0
    watch.observe(nod.HMS_EVENT, msg.SerializeToString(), .2)
    watch.observe("device/status/something/else", b"\x00", .3)
    names = [(n, v) for _, n, v in watch.extras]
    assert ("sport_mode", 2) in names and ("sport_mode", 3) in names
    assert ("obstacle_avoidance_flags", 5) in names
    hms = [v for n, v in names if n == "hms_event"]
    assert hms and hms[0][0] == "0xF0080007" and "pitched" in hms[0][4]
    assert watch.topics["device/status/something/else"] == 1
    assert watch.problem(.25) is None or "late" in watch.problem(.25)
    result = nod.analyse(watch, nod.Nod(False), False)
    assert result["status_extras"] and result["status_topics"]
