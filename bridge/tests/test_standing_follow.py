"""Headset nod with synthetic clocks, a fake headset, a fake Beni and in-memory datagrams only."""
import hmac
import json
import math
import os
import uuid

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import pan_trial, standing_follow as follow, standing_nod as nod
from benibridge.feedback import MODE, POWER, ROBOT
from test_standing_nod import BODY, MANUAL, POWER_INFO, encode, feed, runtime  # noqa: F401

KEY = b"012345678912"


@pytest.mark.parametrize("tenths,engaged,want", [
    # Gain 1.0 at 0.355 deg per count: the camera tilts as far as the head beyond 0.5 deg.
    (0, False, (4, False)), (4, False, (4, False)), (-4, False, (4, False)),
    (5, False, (4, True)), (-5, False, (4, True)), (30, False, (11, True)), (45, False, (15, True)),
    (80, False, (25, True)), (100, False, (31, True)), (250, False, (31, True)),
    (-30, False, (-3, True)), (-100, False, (-23, True)), (-120, False, (-28, True)),
    (-130, False, (-31, True)), (-250, False, (-31, True)),
    (3, True, (4, True)), (2, True, (4, False)), (-2, True, (4, False)),
])
def test_mapping_has_a_deadband_with_hysteresis(tenths, engaged, want):
    assert follow.target(tenths, engaged) == want


def test_gain_one_reaches_both_ends_near_eleven_and_a_half_degrees():
    up = min(t for t in range(0, 251) if follow.target(t, False)[0] == follow.FOLLOW_STEPS)
    down = max(t for t in range(-250, 1) if follow.target(t, False)[0] == -follow.FOLLOW_STEPS)
    assert 98 <= up <= 102 and -131 <= down <= -127 and (up-down)/20 == pytest.approx(11.5, abs=.3)
    assert follow.target(50, False, gain=.5)[0] == follow.NEUTRAL + round(.5*4.5/follow.DEG_PER_COUNT)
    with pytest.raises(ValueError):
        follow.Follow(gain=1.3)


def test_mapping_never_leaves_the_allowlist():
    for engaged in (False, True):
        for tenths in range(-250, 251):
            k, _ = follow.target(tenths, engaged)
            assert -follow.FOLLOW_STEPS <= k <= follow.FOLLOW_STEPS
            assert k == follow.NEUTRAL or (k > follow.NEUTRAL) == (tenths > 0)


class Head:
    """Poses as the Mac receives them: stamp is the challenge time."""

    def __init__(self, pitch=lambda t: 0, period=.025, silent_after=None):
        self.pitch, self.period, self.silent_after = pitch, period, silent_after
        self.next = 0.

    def due(self, now):
        if now >= self.next and (self.silent_after is None or now < self.silent_after):
            self.next = now + self.period
            return True
        return False


def play(pitch=lambda t: 0, body=lambda t, k: BODY, mode=lambda t: MANUAL, seconds=60,
         follow_s=10., silent_after=None, status_after=None, event=None):
    """10 Hz status, 5 ms loop, 40 Hz head. Returns the trial and every (time, request)."""
    watch, trial, sent = nod.Watch(), follow.Follow(follow_s), []
    head = Head(pitch, silent_after=silent_after)
    k = 0
    for i in range(int(seconds*200)):
        now = i*.005
        if head.due(now):
            trial.pose(now, pitch(now), now)
        if i % 20 == 0 and (status_after is None or now < status_after):
            feed(watch, now, body(now, k), mode(now))
        if event:
            event(now, trial)
        trial.tick(now, watch)
        request = trial.request(now)
        watch.label = (trial.phase, request or 0)
        if request is not None:
            k = request
            sent.append((now, request))
            trial.sent_log.append((now, request))
        if trial.phase == "done":
            break
    return trial, watch, sent


def ramp(points):
    """Piecewise linear head pitch in tenths through (time, tenths) points, as a real head moves."""
    def pitch(t):
        for (t0, v0), (t1, v1) in zip(points, points[1:]):
            if t0 <= t < t1:
                return round(v0 + (v1-v0)*(t-t0)/(t1-t0))
        return points[-1][1] if t >= points[-1][0] else points[0][1]
    return pitch


# Begin at 0, check about 1.5 s, centre 3 s, then follow: up 10°, level, down 10°, level.
nodding = ramp([(0, 0), (6, 0), (6.5, 100), (8, 100), (8.5, 0), (9, 0), (9.5, -100), (11, -100),
                (11.5, 0), (60, 0)])


def test_follows_head_bounded_and_slew_limited_then_ends_level():
    trial, watch, sent = play(nodding)
    assert trial.complete and trial.reason is None and trial.phase == "done"
    values = [k for _, k in sent]
    assert values[0] == 0 and values[-1] == 0
    assert max(values) == 31 and min(values) <= -23    # 10 deg up reaches the end; 10 down is -23
    following, ended = trial.follow_at, trial.follow_end
    steps = [(t, b-a) for (t, a), (_, b) in zip(sent, sent[1:]) if a != b]
    assert all(abs(d) <= follow.FOLLOW_STEP for _, d in steps)
    assert all(abs(d) == 1 for t, d in steps if not following <= t < ended)
    slow = [t for t, d in steps if not following <= t < ended]
    assert all(b-a >= nod.RAMP-1e-9 for a, b in zip(slow, slow[1:]) if a >= ended or b < following)
    assert following - sent[0][0] >= follow.CENTER - .01
    assert {k for t, k in sent if t < following} <= set(range(follow.NEUTRAL+1))
    assert [text for _, text in trial.events][-1] == "sequence finished"
    report = follow.analyse(watch, trial)
    json.dumps(report, allow_nan=False)
    assert report["follow_pitch_by_request"]["31"]["readings"] > 0
    assert report["poses"] and report["pose_columns"][:4] == ["ms", "head_tenths", "target", "request"]
    assert len(report["poses"][0]) == len(report["pose_columns"])


def test_nothing_is_sent_before_begin_or_without_a_steady_standing_status():
    trial, _, sent = play(body=lambda t, k: dict(BODY, robot_state=0))
    assert sent == [] and not trial.complete and "not standing" in trial.reason


def test_begin_at_any_head_angle_is_accepted():
    trial, _, sent = play(pitch=lambda t: 80)
    assert trial.complete and trial.reason is None


def stopped_level(trial, sent, when):
    """After a stop: slew-limited return to level, at least SETTLE seconds of level, then nothing."""
    assert trial.reason and not trial.complete and trial.phase == "done"
    stop = next(e[0]/1000 for e in trial.events if e[1].startswith("stopped"))
    assert stop >= when - .01
    values = [k for t, k in sent if t > stop]
    assert values[-1] == 0 and all(abs(b-a) <= 1 for a, b in zip(values, values[1:]))
    changes = [t for (t, a), (_, b) in zip(sent, sent[1:]) if a != b and t > stop]
    assert all(b-a >= nod.RAMP-1e-9 for a, b in zip(changes, changes[1:]))
    nonzero = [t for t, k in sent if k]
    level = [t for t, k in sent if not k and (not nonzero or t > nonzero[-1])]
    assert level[-1] - level[0] >= nod.SETTLE - .01


held_up = ramp([(0, 0), (8.5, 0), (9, 100), (60, 100)])


def run(poses, seconds=60, follow_s=10.):
    """poses(t) gives tenths, None for no pose, or "hold" for the headset's hold answer."""
    watch, trial, sent = nod.Watch(), follow.Follow(follow_s), []
    head = Head()
    for i in range(int(seconds*200)):
        now = i*.005
        if head.due(now):
            value = poses(now)
            if value is not None:
                trial.pose(now, value, now)
        if i % 20 == 0:
            feed(watch, now)
        trial.tick(now, watch)
        k = trial.request(now)
        watch.label = (trial.phase, k or 0)
        if k is not None:
            sent.append((now, k))
            trial.sent_log.append((now, k))
        if trial.phase == "done":
            break
    return trial, watch, sent


@pytest.mark.parametrize("gap", [None, "hold"])
def test_lost_head_holds_then_levels_waits_and_resumes(gap):
    # Head up 10 deg; no poses (or hold answers) from 10 to 15 s; then head up again.
    trial, watch, sent = run(lambda t: gap if 10 <= t < 15 else held_up(t), follow_s=12.)
    assert trial.complete and trial.reason is None
    assert trial.neutral_waits == 1 and trial.neutral_time == pytest.approx(5-follow.GAP_LIMIT, abs=.05)
    held = {k for t, k in sent if 10+pan_trial.POSE_LIMIT+.02 <= t < 10+follow.GAP_LIMIT-.01}
    assert len(held) == 1 and held <= {30, 31}
    level = [k for t, k in sent if 14 <= t < 15]
    assert set(level) <= {follow.NEUTRAL, follow.NEUTRAL-1}
    down = [(t, b-a) for (t, a), (_, b) in zip(sent, sent[1:]) if 10.4 <= t < 14 and a != b]
    assert all(abs(d) == 1 for _, d in down)
    assert all(b[0]-a[0] >= nod.RAMP-1e-9 for a, b in zip(down, down[1:]))
    assert any(k == 31 for t, k in sent if 15.1 <= t < 16)
    report = follow.analyse(watch, trial)
    assert report["neutral_waits"] == 1 and report["neutral_wait_s"] > 4
    assert report["headset_hold_answers"] == (0 if gap is None else trial.hold_answers) 
    if gap:
        assert trial.hold_answers > 100


def test_ten_seconds_without_a_pose_ends_gently():
    trial, _, sent = run(lambda t: None if t >= 9 else held_up(t), follow_s=30.)
    assert trial.reason == "Headset silent"
    stopped_level(trial, sent, 9+follow.SILENT)


def test_any_head_angle_or_speed_keeps_following():
    # Full up, full down and instant 1000 deg/s jumps: never a stop, always inside +-31.
    def wild(t):
        if t < 6:
            return 0
        return (250, -250, 0, 250, 120, -250)[int(t*2) % 6]
    trial, _, sent = run(wild, seconds=30)
    assert trial.complete and trial.reason is None
    values = [k for _, k in sent]
    assert max(values) == follow.FOLLOW_STEPS and min(values) == -follow.FOLLOW_STEPS
    assert all(abs(b-a) <= follow.FOLLOW_STEP for a, b in zip(values, values[1:]))


def test_status_problem_goes_level():
    trial, _, sent = play(held_up, body=lambda t, k: dict(BODY, robot_state=0 if t > 12 else 3))
    assert "not standing" in trial.reason
    stopped_level(trial, sent, 12)


def test_lost_status_goes_level():
    trial, _, sent = play(held_up, status_after=12)
    assert "missing or late" in trial.reason
    stopped_level(trial, sent, 12)


@pytest.mark.parametrize("reason", ["Stopped in Terminal", "Stopped by headset"])
def test_operator_or_headset_stop_goes_level(reason):
    trial, _, sent = play(held_up, event=lambda t, tr: tr.stop(t, reason) if 12 <= t < 12.004 else None)
    assert trial.reason == reason
    stopped_level(trial, sent, 12)


def test_follow_words_cover_the_whole_pitch_channel(runtime):  # noqa: F811
    frames = nod.words(runtime[1], follow.FOLLOW_STEPS)
    assert sorted(frames) == list(range(-31, 32)) and len(set(frames.values())) == 63
    assert len(nod.words(runtime[1])) == 33
    with pytest.raises(nod.Stop):
        nod.words(runtime[1], 32)


def test_headset_disarm_goes_level():
    trial, _, sent = play(lambda t: held_up(t) if t < 12 else None)
    assert trial.reason == "Headset disarmed"
    stopped_level(trial, sent, 12)


def test_ambient_autonomous_interaction_is_accepted():
    trial, _, sent = play(nodding, mode=lambda t: dict(MANUAL, ego_active=1))
    assert trial.complete


def sign(body):
    return body + hmac.digest(KEY, body, "sha256")


def test_headset_nod_prefix_and_wrong_mode():
    hs = pan_trial.Headset(KEY, nod=True)
    sid = str(uuid.uuid4())
    peer = ("192.168.7.40", 5000)
    hs.read(sign(f"pan1 {sid} hello".encode()), peer, 0.)
    ask = hs.ask("nodWait", 1.).decode("ascii", "replace")[:-32]
    n, token = ask.split(" ")[3:5]
    assert hs.read(sign(f"pan1 {sid} pose {n} {token} nwait".encode()), peer, 1.01) == (1., None)
    n, token = hs.ask("nodCheck", 2.)[:-32].decode().split(" ")[3:5]
    assert hs.read(sign(f"pan1 {sid} pose {n} {token} n-45".encode()), peer, 2.01) == (2., -45)
    n, token = hs.ask("nodCheck", 2.5)[:-32].decode().split(" ")[3:5]
    assert hs.read(sign(f"pan1 {sid} pose {n} {token} nhold".encode()), peer, 2.51) == (2.5, "hold")
    n, token = hs.ask("nodCheck", 3.)[:-32].decode().split(" ")[3:5]
    with pytest.raises(pan_trial.Stop, match="Wrong Beni Pan mode"):
        hs.read(sign(f"pan1 {sid} pose {n} {token} t-45".encode()), peer, 3.01)
    with pytest.raises(ValueError):
        pan_trial.Headset(KEY, nod=True, smooth=True, tracking=True)
    assert pan_trial.Headset(KEY, tracking=True).prefix == "t"


class FakeHeadset:
    """Beni Pan in nod mode: hello, then answers each authenticated challenge."""

    def __init__(self, pitch):
        self.sid = str(uuid.uuid4())
        self.pitch = pitch
        self.active = False
        self.phases = []
        self.peer = ("192.168.7.40", 5000)

    def hello(self):
        return sign(f"pan1 {self.sid} hello".encode())

    def answer(self, packet, now):
        assert hmac.compare_digest(packet[-32:], hmac.digest(KEY, packet[:-32], "sha256"))
        _, sid, verb, n, token, phase = packet[:-32].decode().split(" ")
        assert sid == self.sid and verb == "ask"
        self.phases.append(phase)
        if phase in ("nodDone", "halt"):
            return sign(f"pan1 {self.sid} stop".encode())
        if phase == "nodWait" and now > .5:
            self.active = True
        value = f"n{self.pitch(now)}" if self.active else "nwait"
        return sign(f"pan1 {self.sid} pose {n} {token} {value}".encode())


@pytest.mark.parametrize("stop_at", [None, 9.0])
def test_fake_headset_fake_robot_real_transport(monkeypatch, runtime, stop_at):  # noqa: F811
    now = 0.
    monkeypatch.setattr("time.monotonic", lambda: now)
    monkeypatch.setattr("time.sleep", lambda _: None)
    transport, media = runtime
    to_app, to_device, frames, topics = [], [], [], []
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    watch, trial = nod.Watch(), follow.Follow(4.)
    holder = {}

    def make_link():
        holder["link"] = nod.StandingLink(to_device.append,
                                          (private, pair_id, dev.public_key().public_bytes_raw()),
                                          watch, transport, media, steps=follow.FOLLOW_STEPS)
        return holder["link"]

    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)
    observe = device._sample
    device._sample = lambda topic, payload: (topics.append(topic), observe(topic, payload))
    device.ucp.on_hb = lambda raw: frames.append((now, raw)) if len(raw) == 8 else None
    headset = FakeHeadset(ramp([(0, 0), (6.5, 0), (7, 80), (60, 80)]))
    runner = follow.Runner(pan_trial.Headset(KEY, nod=True), trial, watch, make_link)

    def exchange():
        for _ in range(35):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                runner.robot(to_app.pop(0), now)
        pytest.fail("session did not settle")

    runner.head(headset.hello(), headset.peer, 0.)
    for i in range(6000):
        now = i*.005
        if "link" in holder and i % 20 == 0:
            allowed = {raw: k for k, raw in holder["link"].frames.items()}
            late = [allowed[raw] for t, raw in frames if now-t >= .1]
            k = late[-1] if late else 0
            for topic, fields in ((ROBOT, dict(BODY, pitch_angle=-2-4*k, velocity=(3, -4)[i//20 % 2])),
                                  (MODE, MANUAL), (POWER, POWER_INFO)):
                device._put(topic, transport.env_sealed(
                    device.chan.seal(encode(topic, fields), topic=transport.aad_suffix(topic))))
        exchange()
        if stop_at is not None and abs(now-stop_at) < .0025:
            trial.stop(now, "Stopped in Terminal")
        packet = runner.step(now)
        if "link" in holder:
            assert holder["link"].core.ucp.hb_payload is None
        exchange()
        if packet is not None:
            reply = headset.answer(packet, now)
            runner.head(reply, headset.peer, now+.004)
        if trial.phase == "done":
            break
    runner.close()
    exchange()
    link = holder["link"]
    allowed = {raw: k for k, raw in link.frames.items()}
    assert all(raw in allowed for _, raw in frames)
    assert set(topics) <= {transport.TOPIC_SEC_APP}
    values = [allowed[raw] for _, raw in frames]
    assert values[-5:] == [0]*5 and all(abs(b-a) <= follow.FOLLOW_STEP for a, b in zip(values, values[1:]))
    assert sum(link.sent.values()) == len(frames)
    report = follow.analyse(watch, trial)
    json.dumps(report, allow_nan=False)
    assert headset.phases[0] == "nodWait" and "nodCheck" in headset.phases
    if stop_at is None:
        assert trial.complete and trial.reason is None
        assert 25 <= max(values) <= 31                    # 8 deg head is 25, plus lead while rising
        assert {"nodCenter", "nodFollow", "nodEnd"} <= set(headset.phases)
        assert trial.prompt() == "nodDone"
        assert report["follow_pitch_by_request"]["25"]["median_pitch_deg"] == round((-2-100)/10, 2)
    else:
        assert trial.reason == "Stopped in Terminal" and not trial.complete
        assert trial.prompt() == "halt"


def test_runner_reports_wrong_mode_as_a_stop():
    trial = follow.Follow()
    hs = pan_trial.Headset(KEY, nod=True)
    runner = follow.Runner(hs, trial, nod.Watch(), lambda: None)
    sid = str(uuid.uuid4())
    peer = ("192.168.7.40", 5000)
    runner.head(sign(f"pan1 {sid} hello".encode()), peer, 0.)
    ask = runner.step(0.)
    n, token = ask[:-32].decode().split(" ")[3:5]
    runner.head(sign(f"pan1 {sid} pose {n} {token} s12".encode()), peer, .01)
    assert "Wrong Beni Pan mode" in trial.reason and trial.phase == "done"


def test_dither_keeps_the_count_changing_while_holding_and_following():
    trial, watch, sent = play(seconds=40)
    assert trial.complete and trial.toggles > 0
    start = next(t for t, k in sent if k == follow.NEUTRAL)
    end = trial.follow_end
    inside = [(t, k) for t, k in sent if start <= t < end]
    assert {k for _, k in inside} == {follow.NEUTRAL, follow.NEUTRAL-1}
    changes = [start] + [t for (t, a), (_, b) in zip(inside, inside[1:]) if a != b] + [end]
    assert max(b-a for a, b in zip(changes, changes[1:])) <= follow.DITHER + .01
    assert follow.analyse(watch, trial)["dither_toggles"] == trial.toggles


def test_dither_stays_inside_the_allowlist_at_the_lowest_count():
    trial, _, sent = play(ramp([(0, 0), (5.5, 0), (6.5, -250), (60, -250)]), seconds=40)
    held = [k for t, k in sent if trial.follow_at + 3 <= t < trial.follow_end]
    assert set(held) == {-follow.FOLLOW_STEPS, -follow.FOLLOW_STEPS+1}


def test_report_has_ego_share_and_tracking():
    # Beni follows at -0.355 degrees per count from NEUTRAL; the flag is 1 until 9.5 s.
    body = lambda t, k: dict(BODY, pitch_angle=-round(3.55*(k-follow.NEUTRAL)))
    mode = lambda t: dict(MANUAL, ego_active=1 if t < 9.5 else 0)
    trial, watch, _ = play(nodding, body=body, mode=mode)
    report = follow.analyse(watch, trial)
    json.dumps(report, allow_nan=False)
    share = (9.5-trial.follow_at)/(trial.follow_end-trial.follow_at)
    assert report["follow_ego_active_share"] == pytest.approx(share, abs=.03)
    track = report["tracking"]
    assert track["samples"] > 50 and track["correlation"] > .8 and track["best_correlation"] > .9
    assert 0 <= track["best_lag_ms"] <= 400 and track["best_slope"] == pytest.approx(1, abs=.15)
    beats = report["heartbeat_interval"]
    assert beats["median_ms"] == 5 and beats["count"] > 100      # this helper asks every 5 ms loop
    assert report["sent_log"] and report["windows"] and report["reach_deg"]["slow"]["up"] > 9
    assert abs(report["overshoot_deg"]["up"]) < 3 and abs(report["overshoot_deg"]["down"]) < 3


def test_short_pose_gaps_hold_the_request():
    # 0.3 s without a pose at 9 s holds the request; no level-and-wait, no stop.
    trial, watch, sent = run(lambda t: None if 9.0 <= t < 9.3 else held_up(t))
    assert trial.complete and trial.neutral_waits == 0
    assert trial.gap_holds == 1 and .29 <= trial.longest_gap <= follow.GAP_LIMIT
    during = {k for t, k in sent if 9.0+pan_trial.POSE_LIMIT+.01 <= t < 9.3}
    assert len(during) == 1
    report = follow.analyse(watch, trial)
    assert report["pose_gap_holds"] == 1 and report["longest_pose_gap_ms"] >= 290


def test_follow_moves_16_counts_a_heartbeat():
    trial = follow.Follow(10.)
    trial.phase, trial.k, trial.goal, trial.moved = "follow", -1, 31, 0.
    trial.follow_at = 0.
    seen = [trial.request(i*nod.PERIOD) for i in range(1, 4)]
    assert seen == [15, 31, 31] and follow.FOLLOW_STEP == 16 and follow.GAP_LIMIT > pan_trial.POSE_LIMIT


def test_holding_and_following_ask_the_headset_twice_as_often():
    class Hand:
        peer = ("192.168.7.40", 5000)
        rtt_ms = []
        def ask(self, phase, now):
            return now
    trial = follow.Follow()
    runner = follow.Runner(Hand(), trial, None, lambda: None)
    for phase, period in (("wait", follow.ASK), ("follow", follow.FAST_ASK)):
        trial.phase = phase
        times = [t for t in (i*.001 for i in range(200)) if runner.step(t) is not None]
        assert min(b-a for a, b in zip(times[1:], times[2:])) == pytest.approx(period, abs=.0015)
    assert follow.FAST_ASK == .0125


def test_lead_predicts_ahead_clamps_and_resets_on_a_gap():
    ramp_poses = [(i*.025, 10*i*.025) for i in range(5)]       # 10 deg/s
    rate = follow.head_rate([r for r in ramp_poses if ramp_poses[-1][0]-r[0] <= follow.RATE_WINDOW])
    assert rate == pytest.approx(10)
    assert follow.predict(1.0, rate, .15) == pytest.approx(2.5)
    assert follow.predict(0, 200, .15) == follow.LEAD_CLAMP
    fast = [(i*.0125, 20*i) for i in range(5)]                    # 1600 deg/s
    assert follow.head_rate(fast) == follow.RATE_LIMIT
    assert follow.predict(0, -200, .3) == -follow.LEAD_CLAMP
    assert follow.head_rate([(0, 0), (.07, 1), (.08, 2)]) > 0       # a 70 ms gap still fits
    assert follow.head_rate([(0, 0), (.025, 1)]) is None            # too few
    assert follow.head_rate([(0, 0), (.005, 1), (.01, 2)]) is None  # under 20 ms of poses
    trial = follow.Follow(lead=.15)
    trial.phase = "follow"
    for i in range(5):
        trial.pose(i*.025, i*5, i*.025)                          # 20 deg/s
    assert trial.rate == pytest.approx(20) and trial.predicted == pytest.approx(2.0+3.0)
    trial.pose(.21, 20, .21)                                     # after a 110 ms gap
    kept = 20*math.exp(-.11/follow.RATE_DECAY)                   # 2 poses in 120 ms: rate fades
    assert trial.rate == pytest.approx(kept) and trial.predicted == pytest.approx(2.0+.15*kept)


def test_dead_reckoning_moves_through_a_gap_then_freezes():
    trial = follow.Follow(lead=0.)
    trial.phase = "follow"
    for i in range(5):
        trial.pose(i*.025, 20 + i*5, i*.025)                     # 2 deg, rising 20 deg/s
    last = .1
    goals = [trial.aim(last+dt)[0] for dt in (0, .05, .1, .145, .2, .3)]
    assert goals[0] < goals[1] < goals[2] < goals[3]            # keeps moving between poses
    assert goals[3] == goals[4] == goals[5]                      # frozen at POSE_LIMIT
    trial.rate = 1000.
    assert trial.aim(last+.1)[0] == follow.target(round((4+follow.LEAD_CLAMP)*10), True)[0]


def test_heartbeats_keep_a_true_50_hz_grid():
    class Ucp:
        hb_payload, st, rx_hold, connected = None, {}, False, True
    class Core:
        ucp, state = Ucp(), "ready"
        def tick(self):
            pass
    class Trial:
        phase = "follow"
        def tick(self, now, watch):
            pass
        def request(self, now):
            return 4
    link = object.__new__(nod.StandingLink)
    link.core, link.opened, link.authenticated, link.watch = Core(), 0., True, nod.Watch()
    link.next_frame, link.log, sends = 0, [], []
    link._send = sends.append
    loops = [i*.007 for i in range(300)]                         # a 7 ms loop
    for now in loops:
        link.update(Trial(), now)
    times = [t for t, _ in link.log]
    gaps = [b-a for a, b in zip(times, times[1:])]
    assert len(times) == pytest.approx(loops[-1]/nod.PERIOD, abs=2) and min(gaps) > .01
    link.next_frame, link.log = 0, []
    for now in [5.0, 5.001, 5.002, 5.021, 5.4, 5.401, 5.42]:     # a 0.4 s stall
        link.update(Trial(), now)
    assert [t for t, _ in link.log] == [5.0, 5.021, 5.4, 5.42]


def test_lead_and_dither_never_leave_the_allowlist():
    for lead in (0, .15, .3):
        for pitch in (ramp([(0, 0), (5.5, 0), (6.3, 250), (60, 250)]),
                      ramp([(0, 0), (5.5, 0), (6.3, -250), (60, -250)])):
            trial = follow.Follow(10., lead=lead)
            watch = nod.Watch()
            head = Head(pitch)
            values = []
            for i in range(int(30*200)):
                now = i*.005
                if head.due(now):
                    trial.pose(now, pitch(now), now)
                if i % 20 == 0:
                    feed(watch, now)
                trial.tick(now, watch)
                k = trial.request(now)
                if k is not None:
                    values.append(k)
                if trial.phase == "done":
                    break
            assert values and all(-follow.FOLLOW_STEPS <= k <= follow.FOLLOW_STEPS for k in values)
            assert trial.reason is None


@pytest.mark.parametrize("text,want", [
    ("HEADNOD", (False, follow.LEAD, follow.GAIN)), ("headnod long", (True, follow.LEAD, follow.GAIN)),
    ("HEADNOD 0", (False, 0., follow.GAIN)), ("HEADNOD 0.2", (False, .2, follow.GAIN)),
    ("HEADNOD LONG 0.1", (True, .1, follow.GAIN)), ("HEADNOD 0.1 0.8", (False, .1, .8)),
    ("HEADNOD LONG 0 1.2", (True, 0., 1.2)),
])
def test_prompt_chooses_the_lead_and_gain(text, want):
    assert follow.parse(text) == want


@pytest.mark.parametrize("text", ["", "NOD", "HEADNOD 0.5", "HEADNOD -0.1", "HEADNOD x",
                                  "HEADNOD 0.1 1.3", "HEADNOD 0.1 0.2", "HEADNOD 0.1 1 2"])
def test_prompt_refuses_other_answers(text):
    with pytest.raises(follow.Stop):
        follow.parse(text)


def test_report_lag_matches_a_delayed_body():
    # Body follows the head with a fixed 0.4 s delay.
    history = []
    def body(t, k):
        history.append((t, nodding(t)))
        past = [v for tt, v in history if tt <= t-.4]
        return dict(BODY, pitch_angle=-(past[-1] if past else 0)//3)
    trial, watch, _ = play(nodding, body=body)
    report = follow.analyse(watch, trial)
    assert 300 <= report["lag_ms"]["head_to_pitch"] <= 500
    assert report["lag_ms"]["head_to_request"] <= 100
    assert report["overshoot_deg"] is not None and report["follow_pitch_rate_max_deg_s"] > 0


def test_mapping_is_continuous_at_the_deadband_edge():
    ks = [follow.target(t, True)[0] for t in range(5, 60)]
    assert ks[0] == follow.NEUTRAL and all(abs(b-a) <= 1 for a, b in zip(ks, ks[1:]))
    ks = [follow.target(-t, True)[0] for t in range(5, 60)]
    assert ks[0] == follow.NEUTRAL and all(abs(b-a) <= 1 for a, b in zip(ks, ks[1:]))


def test_headset_stop_before_any_answer_suggests_beni_nod():
    trial = follow.Follow()
    hs = pan_trial.Headset(KEY, nod=True)
    runner = follow.Runner(hs, trial, nod.Watch(), lambda: None)
    sid = str(uuid.uuid4())
    peer = ("192.168.7.40", 5000)
    runner.head(sign(f"pan1 {sid} hello".encode()), peer, 0.)
    runner.step(0.)
    runner.head(sign(f"pan1 {sid} stop".encode()), peer, .01)
    assert trial.reason == "Stopped by headset" and trial.phase == "done"
    assert follow.analyse(nod.Watch(), trial)["hint"] == follow.HINT
    later, _, _ = play(held_up, event=lambda t, tr: tr.stop(t, "Stopped by headset") if 12 <= t < 12.004 else None)
    assert "hint" not in follow.analyse(nod.Watch(), later)
