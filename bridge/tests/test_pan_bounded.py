"""Supervised pan, mocked IMU and camera. Never uses hardware or a socket."""
import pytest

pytest.importorskip("nebi")
from benibridge.pan_bounded import BoundedGuard, BoundedPeer, BoundedTrial, response_timing
from benibridge.pan_monitor import Monitor
from benibridge.feedback import MODE, POWER, ROBOT
from benibridge.pan_trial import Stop
from benibridge.folded_pan import run
from test_pan_tracking import Bench
from test_pan_live_turns import drive, active
from test_folded_pan import PEER, KEY, packet


def setup():
    b = Bench()
    b.guard = BoundedGuard(Monitor())
    b.trial = BoundedTrial()
    return b


def test_signed_mode_stays_separate():
    h = BoundedPeer(KEY, Monitor())
    h.read(packet("hello"), PEER, 1.)
    for index, field in enumerate(["f50:0", "v50:0", "bwait:0", "b130:0"], 1):
        token = h.ask("boundedWait", 1.)[:-32].decode().split()[4]
        data = packet(f"pose {index} {token} {field}")
        if index < 3:
            with pytest.raises(Stop, match="Wrong Beni Pan mode"):
                h.read(data, PEER, 1.01)
        else:
            assert h.read(data, PEER, 1.01) == (1., None if index == 3 else 130)
    with pytest.raises(ValueError):
        BoundedPeer(KEY, None)


def test_starts_only_from_centre_and_stays_neutral_on_instant_excursions():
    b = setup()
    assert b.trial.prompt(0) == "boundedWait"
    for i in range(100):
        b.trial.pose(i/100, 130)
    assert b.trial.start is None
    drive(b, pose=lambda t: 0 if t < 3 else [130, 0, 100, -100][round(t*60)%4])
    assert b.trial.phase == "done" and b.trial.prompt(19) == "boundedDone"
    assert not active(b) and b.trial.paused
    assert b.trial.summary()["fast_changes"] > 0


@pytest.mark.parametrize("y", [-130, 101, -101, 129, 131, 200])
def test_wrong_marker_never_arms(y):
    with pytest.raises(Stop, match="Invalid supervised target"):
        BoundedTrial().pose(0, y)


@pytest.mark.parametrize("sign", [-1,1])
def test_stable_saturated_target_then_look_away(sign):
    b = setup()
    def trajectory(t):
        if t < 3 or t >= 7:
            return 0
        return 100*sign if t < 5 else 130
    drive(b, pose=trajectory, gain=7/6)
    assert b.trial.phase == "done" and active(b)
    assert all(0 < v*sign <= 6 for v in active(b))
    assert all(3.135 <= t < 5 for t, v in b.output if v)
    assert b.trial.peak <= 120 and b.trial.pause_count == 1
    assert not b.trial.paused and b.trial.needs_input and b.output[-1][1] == 0


@pytest.mark.parametrize("target", [130,-100,0])
def test_interrupt_during_sweep_neutral_then_no_replay(target):
    b = setup()
    def pose(t):
        if t < 3 or t >= 6:
            return 0
        return 100 if t < 3.38 else target
    drive(b, pose=pose, gain=7/6)
    assert b.trial.phase == "done" and b.trial.sides == [1]
    assert b.trial.steps[0]["end"] == "angle pause"
    assert all(v == 0 for t, v in b.output if t >= 3.40)


def test_no_unrequested_restart_after_recentre():
    b = setup()
    def pose(t):
        if 3. < t < 4.:
            return 130
        if 4.25 < t < 4.9 or 9 < t < 11:
            return -60
        return 0
    drive(b, pose=pose, gain=7/6)
    assert any(t >= 9 and v < 0 for t,v in b.output)
    assert not any(t < 9 and v != 0 for t,v in b.output)


def test_freshness_and_camera_faults_still_stop():
    with pytest.raises(Stop, match="angle expired"):
        drive(setup(), dropout=lambda t: t > 3)
    with pytest.raises(Stop, match="view stopped advancing"):
        drive(setup(), camera_until=3)


def test_bounded_mode_has_distinct_manual_confirmation(monkeypatch, tmp_path):
    with pytest.raises(ValueError):
        run(tmp_path, bounded=True, live=True)
    monkeypatch.setattr("benibridge.folded_pan.load_key", lambda: bytes(32))
    for answer in ["VIEW", "VIEW PILOT", "PILOT", "TURNS", "LIVE", "BOUNDED PILOT PILOT", ""]:
        monkeypatch.setattr("builtins.input", lambda *_: answer)
        with pytest.raises(Stop, match="Cancelled"):
            run(tmp_path, bounded=True)

def test_charging_blocks_bounded_pan():
    b = setup()
    b.guard.sample(POWER, dict(soc=70, abnormal_flags=0, power_bits=3), 0.)
    with pytest.raises(Stop, match="Charging"):
        drive(b)
    assert not active(b)


@pytest.mark.parametrize("answer,automatic", [
    ("BOUNDED PILOT", True), ("BOUNDED", False), ("BOUNDED LONG PILOT", True),
])
def test_bounded_camera_selection_requires_own_code(monkeypatch, tmp_path, answer, automatic):
    from contextlib import nullcontext
    from types import SimpleNamespace
    from benibridge import check_camera_handoff, folded_pan, pan_video
    events = []
    sock = SimpleNamespace(bind=lambda _: None, connect=lambda _: None, setblocking=lambda _: None)

    def session(head, robot, identity, runtime, handset, trial, guard, report, **kwargs):
        assert type(trial) is BoundedTrial and type(handset) is BoundedPeer
        assert type(guard) is BoundedGuard and guard.monitor is handset.monitor
        assert trial.automatic_only is report["automatic_stream_only"] is automatic
        assert not guard.started and trial.start is None and handset.peer is None
        assert kwargs["display"].startswith("15-digit" if "LONG" in answer else "6-digit")
        events.append("setup")
        report.update(tracking=trial.summary(), sent={"neutral": 0, "left": 0, "right": 0})
        raise folded_pan.SilentCamera("Silent")

    monkeypatch.setattr(folded_pan, "session", session)
    monkeypatch.setattr(folded_pan, "load_key", lambda: b"z"*32)
    monkeypatch.setattr("builtins.input", lambda _: events.append("prompt") or answer)
    monkeypatch.setattr(check_camera_handoff, "wait_for_route",
                        lambda *_: events.append("check") or "192.168.7.19")
    monkeypatch.setattr(folded_pan.paired, "load_pair", lambda *_: ())
    monkeypatch.setattr(folded_pan.paired_runtime, "load", lambda: (None, None))
    monkeypatch.setattr(folded_pan, "words", lambda *a, **k: None)
    monkeypatch.setattr(folded_pan.socket, "socket", lambda *_: nullcontext(sock))
    monkeypatch.setattr(pan_video, "PanVideo", lambda *_: SimpleNamespace(close=lambda: events.append("closed")))
    with pytest.raises(folded_pan.SilentCamera):
        run(tmp_path, bounded=True)
    assert events == ["prompt", "check", "setup", "closed"]


def test_bounded_pilot_silent_stream_never_switches_or_moves():
    from types import SimpleNamespace
    from benibridge import folded_pan
    calls = []
    core = SimpleNamespace(query_video=lambda: calls.append("status") or 7, reply=lambda *_: None,
                           key_picture=lambda: calls.append("key"), state="ready",
                           ucp=SimpleNamespace(connected=True), close=lambda: calls.append("closed"))
    link = object.__new__(folded_pan.FoldedLink)
    link.core = core
    link.preview = folded_pan.paired.PreviewStartup(core)
    link.issued, link.automatic_only = False, True
    link.camera = {}
    link.guard = BoundedGuard(Monitor())
    for now in (0.,1.25,3.,6.,7.95):
        link._preview(now)
    link.close()
    assert calls == ["status", "closed"] and not link.camera["preview_requested"]


@pytest.mark.parametrize("scenario", ["two timeouts", "route changed", "direct", "closed",
                                      "unknown", "queued", "previously ready", "stop"])
def test_owner_timeout_before_code_rebuilds_everything_only_once(monkeypatch, tmp_path, scenario):
    import json
    from types import SimpleNamespace
    from benibridge import check_camera_handoff, folded_pan, pan_video
    from benibridge.camera_stats import CameraStats

    now, events, guards = [10.], [], []
    address = "192.168.7.19"

    def route(report, label, expected):
        if expected is not None:
            assert expected == address and events[-4:] == ["link", "decoder", "socket", "socket"]
            if scenario == "route changed":
                return "192.168.7.21"
        events.append("route")
        return address

    class Socket:
        def __enter__(self): return self
        def __exit__(self, *_): events.append("socket")
        def bind(self, *_): pass
        def setblocking(self, *_): pass
        def connect(self, *_): pass
        def send(self, *_): pytest.fail("No transmission")

    def link(send, identity, guard, *args, **kwargs):
        guards.append(guard)
        # Model the 17:41 raw packet counts. The actual stage was unrecorded.
        ucp = SimpleNamespace(flag_counts={4:2330}, st={"dgrams":2338}, hb_payload=None,
                              rx_hold=[1] if scenario == "queued" else [])
        state = {"closed":"closed", "unknown":"unrecognised stage"}.get(scenario, "hello")
        core = SimpleNamespace(state=state, ucp=ucp)
        def close():
            events.append("link")
            core.state = "closed"
        return SimpleNamespace(core=core, guard=guard, warm_camera=lambda _: None, close=close,
            ready=False, authenticated=scenario == "previously ready", issued=False,
            camera=dict(segments=0, key_requests=0, preview_requested=False, preview_reply=None),
            camera_stats=CameraStats(), sent={-1:0, 0:0, 1:0}, active_packets=[], neutral_edges=[],
            preview=SimpleNamespace(auth_at=None, query_seq=None, start_seq=None))

    def wait(*_):
        now[0] += 7.1
        return ([folded_pan.sys.stdin] if scenario == "stop" else []), [], []

    monkeypatch.setattr(folded_pan, "time", SimpleNamespace(monotonic=lambda: now[0],
                        strftime=lambda pattern: "attempt-%s.json" % len(guards)))
    monkeypatch.setattr(folded_pan, "select", SimpleNamespace(select=wait))
    monkeypatch.setattr(folded_pan, "ArrivalClock", lambda _: None)
    monkeypatch.setattr(folded_pan, "FoldedLink", link)
    monkeypatch.setattr(folded_pan, "load_key", lambda: b"z"*32)
    monkeypatch.setattr("builtins.input", lambda _: "BOUNDED" if scenario == "direct" else "BOUNDED PILOT")
    monkeypatch.setattr(check_camera_handoff, "wait_for_route", route)
    monkeypatch.setattr(folded_pan.paired, "load_pair", lambda *_: ())
    monkeypatch.setattr(folded_pan.paired_runtime, "load", lambda: (None, None))
    monkeypatch.setattr(folded_pan, "words", lambda *a, **k: None)
    monkeypatch.setattr(folded_pan.socket, "socket", lambda *_: Socket())
    monkeypatch.setattr(pan_video, "PanVideo", lambda *_: SimpleNamespace(
        close=lambda: events.append("decoder"), summary=lambda: dict(decoded=0, peak_pending=0)))
    expected = {"route changed":"route changed", "stop":"Stopped in Terminal"}.get(
        scenario, "Owner authentication timed out")
    with pytest.raises(Stop, match=expected):
        run(tmp_path, bounded=True)
    count = 2 if scenario == "two timeouts" else 1
    assert len(set(guards)) == count and all(not guard.started for guard in guards)
    assert events == ["route", "link", "decoder", "socket", "socket"] * count
    reports = [json.loads(path.read_text()) for path in sorted(tmp_path.iterdir())]
    assert len(reports) == count
    for i, report in enumerate(reports, 1):
        assert report["owner_attempt"] == i
        assert report["camera_transport"]["video_headers"] == 2330
        assert not report["camera_first"]["code_shown"] and not any(report["sent"].values())
        assert "unrecognised stage" not in str(report)
    if count == 2:
        assert reports[1]["previous_owner_stage"] == "hello" and reports[1]["automatic_stream_only"]
        for key, value in (("begin_received",True), ("headset_connected",True),
                           ("status_fault","fault"), ("last_phase","tracking")):
            assert not folded_pan.can_retry_owner(dict(reports[0], **{key:value}))
        for group, key, value in (("camera_first","code_shown",True), ("sent","neutral",1),
                                  ("camera_transport","delivery_errors",1),
                                  ("camera_startup","preview_requested",True),
                                  ("monitor","submitted",1)):
            changed = dict(reports[0][group], **{key:value})
            assert not folded_pan.can_retry_owner(dict(reports[0], **{group:changed}))


def cadence(trial, end, period=.524, width=.100):
    for i in reversed(range(5)):
        stamp = end-i*period
        trial.radio_gap(stamp-width, stamp)


def test_only_a_consistent_cadence_defers_and_it_expires():
    b = setup()
    for i in range(4):
        b.trial.radio_gap(.524*i, .524*i+.1)
    assert b.trial.next_break is None
    b.trial.radio_gap(.524*4,.524*4+.1)
    end = .524*4+.1
    assert b.trial.next_break == pytest.approx(end+.404)
    assert not b.trial._near_break(end+.15, .24)
    assert b.trial._near_break(end+.17, .24)
    assert b.trial._near_break(end+.41)
    assert not b.trial._near_break(end+.61)
    assert b.trial.next_break is None
    cadence(b.trial, 6)
    b.trial.radio_gap(6.6, 6.7)
    assert b.trial.next_break is None
    cadence(b.trial, 11)
    b.trial.radio_gap(11.32, 11.525)
    assert not b.trial.radio_ends and b.trial.next_break is None


def test_turn_withdrawn_before_gap_does_not_replay():
    b = setup()
    drive(b, 3, pose=lambda t: 0)
    cadence(b.trial, 2.81)
    drive(b, 3.38, pose=lambda t: 60 if 3 < t < 3.30 else 0)
    assert b.trial.deferred and not active(b)
    b.trial.radio_gap(3.234,3.334)
    drive(b, pose=lambda _: 0)
    assert b.trial.phase == "done" and not b.trial.sides and not active(b)


def delayed_picture(side=1, enabled=True):
    b = setup()
    b.trial.overlap_checks = enabled
    drive(b, 3., pose=lambda _: 0)
    cadence(b.trial, 2.81)
    drive(b, 3.34, pose=lambda _: side*60, camera_until=3.23,
          dropout=lambda t: t >= 3.235, shared=True)
    b.trial.radio_gap(3.234, 3.334)
    drive(b, 3.425, pose=lambda _: side*60, camera_until=3.23)
    assert b.guard.control_enabled and not active(b)
    assert b.trial.hold is None
    if enabled:
        assert b.trial.picture_hold[0] > 3.334
    return b


@pytest.mark.parametrize("side", [-1, 1])
def test_overlapping_checks_save_wait_only_after_picture_and_pose(side):
    for enabled in (False, True):
        b = delayed_picture(side, enabled)
        drive(b, 3.445, pose=lambda _: side*60)
        assert b.guard.monitor.presented > 3.334
        assert b.trial.last >= b.guard.monitor.presented
        assert b.trial.overlap_starts == int(enabled)
        drive(b, 4.35, pose=lambda _: side*60)
        first = next((t, v) for t, v in b.output if v)
        assert first == (3.44 if enabled else 3.48, side)
        assert b.trial.sides == [side] and len(b.trial.steps) == 1


@pytest.mark.parametrize("block", ["release","reverse","pause","body","mode","new gap","missing video"])
def test_overlapping_evidence_cannot_launch_without_all_gates(block):
    b = delayed_picture()
    if block == "missing video":
        with pytest.raises(Stop, match="camera view"):
            drive(b, 3.48, pose=lambda _: 60, camera_until=3.23)
        assert not active(b)
        return
    if block in ("release", "reverse", "pause"):
        b.trial.pose(3.423, {"release": 0, "reverse": -60, "pause": 130}[block])
        assert b.trial.picture_hold is None
    elif block == "new gap":
        b.trial.radio_gap(3.335, 3.424)
    else:
        b.guard.last[ROBOT if block == "body" else MODE] = 3.333
    drive(b, 3.445, pose=lambda _: 60)
    assert not active(b) and b.trial.overlap_starts == 0


def test_held_angle_without_a_new_challenge_does_not_advance_the_hold():
    b = delayed_picture()
    drive(b, 3.445, pose=lambda _: 60, dropout=lambda _: True)
    assert not active(b) and b.trial.overlap_starts == 0


@pytest.mark.parametrize("sign", [-1,1])
def test_early_neutral_still_checks_feedback_and_never_retries(sign):
    b = setup()
    pose = lambda t: sign*60 if t >= 3 else 0
    # Place the gap after the deliberate gesture and neutral preamble.
    drive(b, 3.14, pose=pose)
    cadence(b.trial, 3.14)
    drive(b, pose=pose, gain=7/6)
    assert b.trial.phase == "done"
    assert b.trial.sides == [sign]
    assert b.trial.summary()["shortened_sweeps"] == 1
    assert b.trial.steps[0]["end"] == "before radio gap"
    assert all(t < 3.545 for t,v in b.output if v)
    assert b.output[-1][1] == 0


@pytest.mark.parametrize("failure", ["camera","input","feedback"])
def test_anticipation_cannot_mask_missing_camera_pose_or_motor_response(failure):
    b = setup()
    drive(b, 3, pose=lambda t: 0)
    cadence(b.trial, 3.)
    with pytest.raises(Stop, match={"camera":"view stopped","input":"angle expired","feedback":"Head response"}[failure]):
        drive(b, pose=lambda t: 60, camera_until=3. if failure == "camera" else 20.,
              dropout=lambda t: failure == "input" and t>3., gain=0 if failure=="feedback" else 1.)


def speed(b, stamp, v):
    b.guard.sample(ROBOT, dict(robot_state=0, abnormal_flags=0, pitch_angle=-11,
                                roll_angle=-4, gimbal_angle=b.angle, velocity=v), stamp)


def test_bounded_countdown_no_gesture_never_sends_even_neutral():
    from benibridge.folded_pan import FoldedLink
    b = setup()
    drive(b, pose=lambda t: 25 if 3.01 <= t < 3.04 else 0)
    assert b.trial.phase == "done" and b.guard.started
    assert not b.output and b.trial.summary()["control_enabled_ms"] is None
    link = object.__new__(FoldedLink)
    link.guard = b.guard
    with pytest.raises(Stop, match="before a supervised gesture"):
        link._send(0)


@pytest.mark.parametrize("v", [-1, 1])
def test_disarmed_speed_requires_new_baseline_centre_and_fresh_intent(v):
    b = setup()
    # Simulate the event 0.3 s into the countdown, while facing forward.
    drive(b, 2.295, pose=lambda _: 0)
    assert b.guard.started and not b.guard.control_enabled
    deadline = b.trial.deadline
    speed(b, 2.294, v)
    drive(b, 2.9, pose=lambda _: 0)
    assert b.trial.prompt(2.9) == "boundedCheck"
    drive(b, 3.7, pose=lambda _: 0)
    assert b.trial.prompt(3.7) == "boundedCenter" and b.trial.paused
    # A turn made during the recheck may never start the controller, even
    # if held after a full second of zero readings.
    drive(b, 6, pose=lambda _: 60)
    drive(b, 7.3, pose=lambda _: 0)
    assert not b.output and not b.trial.paused and b.trial.needs_input
    assert b.trial.prompt(7.3).startswith("bounded10")
    drive(b, pose=lambda t: -60 if t > 7.5 else 0)
    assert b.trial.phase == "done" and b.trial.deadline == deadline
    assert active(b) and all(value < 0 for value in active(b))
    assert b.output[0][0] > 7.5 and all(v == 0 for t,v in b.output[:6])
    assert b.trial.summary()["disarmed_speed_recheck_ms"] == 2301
    assert b.trial.summary()["control_enabled_ms"] > 7500


def test_disarmed_speed_never_extends_deadline_or_replays_turn():
    b = setup()
    drive(b, 2.295, pose=lambda _: 0)
    speed(b, 2.294, -1)
    drive(b, pose=lambda _: 60)
    assert not b.output and b.trial.phase == "done" and b.index/200 < 18


def test_idle_motion_still_detected_during_recheck():
    b = setup()
    drive(b, 2.295, pose=lambda _: 0)
    speed(b, 2.294, -1)
    b.angle -= 15
    with pytest.raises(Stop, match="Unexpected motion while neutral"):
        drive(b)
    assert not b.output


def test_recheck_discards_pending_intent_before_a_packet_can_be_sent():
    b = setup()
    pose = lambda t: min(60, max(0, round((t-2.1)*150)))
    while b.trial.intent is None and b.index < 600:
        drive(b, (b.index+1)/200, pose=pose)
    assert b.trial.intent and not b.output
    speed(b, b.index/200, 1)
    drive(b, pose=pose)
    assert not b.output and not b.guard.control_enabled


@pytest.mark.parametrize("v", [6, -2, None])
def test_disarmed_larger_or_missing_speed_is_a_fault(v):
    b = setup()
    drive(b, 2.295, pose=lambda _: 0)
    speed(b, 2.294, v)
    with pytest.raises(Stop, match="Body velocity"):
        drive(b)
    assert not b.output


@pytest.mark.parametrize("other,reason", [
    ("again","Repeated body speed"), ("same time","without a new sample"),
    ("video","camera view"), ("expiry","angle expired"), ("power","Charging")])
def test_disarmed_speed_cannot_hide_faults(other, reason):
    b = setup()
    t = 2.295
    drive(b, t, pose=lambda _: 0)
    speed(b, t-.001, -1)
    if other == "again":
        speed(b, t, 1)
    if other == "same time":
        speed(b, t-.001, 0)
    if other == "power":
        b.guard.sample(POWER, dict(soc=60, power_bits=3, abnormal_flags=0), t)
    with pytest.raises(Stop, match=reason):
        drive(b, camera_until=2.3 if other == "video" else 20.,
              dropout=lambda _: other == "expiry")
    assert not b.output


def test_initial_setup_still_expires_with_unstable_status():
    b = setup()
    with pytest.raises(Stop, match="No stable folded status within nine seconds"):
        for i in range(1, 21):
            drive(b, i*.5, pose=lambda _: 0)
            speed(b, i*.5-.001, -1)
    assert not b.output and b.trial.deadline is None


@pytest.mark.parametrize("event", [8.509, 9.295, 13.295])
def test_post_countdown_speed_uses_own_clock_without_extending_trial(event):
    b = setup()
    drive(b, event, pose=lambda _: 0)
    end = b.trial.deadline
    speed(b, event, -1)
    drive(b, event+.55, pose=lambda _: 60)
    assert b.trial.prompt(event+.55) == "boundedCheck" and not b.output
    drive(b, event+1.5, pose=lambda _: 60)
    assert b.trial.prompt(event+1.5) == "boundedCenter" and not b.output
    drive(b, event+2.55, pose=lambda _: 0, dropout=lambda t: event+2 < t < event+2.1)
    assert b.trial.speed_check.completed is None
    drive(b, event+2.85, pose=lambda _: 0)
    check = b.trial.summary()["speed_recovery"]
    assert check["completed_ms"] > check["settled_ms"] + 1000
    assert check["centered_ms"] >= 1000 and check["new_pictures"] >= 3
    assert not b.output and b.trial.deadline == end
    drive(b, pose=lambda _: -50)
    assert b.trial.phase == "done" and b.trial.sides == [-1]
    assert all(t < end for t,v in b.output if v)


def test_speed_just_before_zero_exits_disarmed_with_no_extension():
    b = setup()
    drive(b, 16.8, pose=lambda _: 0)
    end = b.trial.deadline
    speed(b, 16.799, 1)
    drive(b, pose=lambda _: 60)
    assert b.trial.phase == "done" and b.trial.speed_check.completed is None
    assert not b.output and end <= (b.index-1)/200 <= end+.005


@pytest.mark.parametrize("v", [-1, 1])
@pytest.mark.parametrize("after_active", [False, True])
def test_first_neutral_latches_hard_velocity_stop(v, after_active):
    b = setup()
    pose = lambda t: 60 if t >= 3 else 0
    while not (active(b) if after_active else b.output) and b.index < 800:
        drive(b, (b.index+1)/200, pose=pose)
    assert b.guard.control_enabled and b.output and bool(active(b)) == after_active
    before = b.output.copy()
    speed(b, b.index/200, v)
    # Even an immediate zero cannot undo this fault.
    speed(b, b.index/200, 0)
    with pytest.raises(Stop, match="Body velocity"):
        drive(b, pose=pose)
    assert b.output == before


def finish_pose(t, last_turn=16.0):
    return -30 if 3 < t < 6 else 60 if t >= last_turn else 0


def test_last_turn_already_neutral_at_zero_counts_towards_finish():
    # As in the first physical run, the final radio gap starts ~90 ms
    # after the countdown. A settled response and 550 ms of neutral
    # requests are required. The signed poses and movements are synthetic.
    b = setup()
    drive(b, 16.99, pose=finish_pose)
    assert b.trial.end_timing(16.99)["stage"] == "countdown"
    deadline = b.trial.deadline
    drive(b, deadline+.04, pose=finish_pose)
    timing = b.trial.end_timing(deadline+.04)
    assert timing["stage"] == "finishing" and not timing["response_pending"]
    assert 400 < timing["neutral_ms"] < 550
    drive(b, pose=finish_pose, dropout=lambda t: t > deadline+.09, shared=True)
    timing = b.trial.end_timing((b.index-1)/200)
    assert timing["stage"] == "done" and 550 <= timing["neutral_ms"] < 560
    assert 0 < timing["relative_to_deadline_ms"] < 90
    assert b.trial.prompt(19) == "boundedDone" and len(b.trial.steps) == 3
    assert all(not v for t,v in b.output if t >= deadline)


@pytest.mark.parametrize("last_turn", [14., 16.1, 16.5])
def test_finish_requires_every_response_and_never_adds_motion(last_turn):
    b = setup()
    drive(b, pose=lambda t: finish_pose(t, last_turn))
    assert b.trial.phase == "done" and len(b.trial.steps) == len(b.trial.sides) == 3
    end = (b.index-1)/200
    last_active = max(t for t,v in b.output if v)
    assert last_active < b.trial.deadline <= end
    assert end-b.trial.neutral_from >= .550
    assert end == pytest.approx(max(b.trial.deadline, b.trial.neutral_from+.550), abs=.006)


def test_expired_head_input_while_finishing_still_fails():
    b = setup()
    with pytest.raises(Stop, match="Headset angle expired"):
        drive(b, pose=lambda t: finish_pose(t, 16.2), dropout=lambda t: t>17.04)
    timing = b.trial.end_timing(b.index/200)
    assert timing["stage"] == "finishing" and timing["neutral_ms"] < 550
    assert all(not v for t,v in b.output if t >= b.trial.deadline)


@pytest.mark.parametrize("failure", ["speed", "camera", "heading"])
def test_finishing_does_not_hide_status_or_camera_faults(failure):
    b = setup()
    drive(b, 17.025, pose=finish_pose)
    if failure == "speed":
        speed(b, 17.024, 1)
    elif failure == "camera":
        b.guard.monitor.presented = 16.7
    else:
        b.angle -= 25
        speed(b, 17.024, 0)
    reason = {"speed":"Body velocity", "camera":"camera view", "heading":"Unexpected motion"}
    with pytest.raises(Stop, match=reason[failure]):
        drive(b, pose=finish_pose, camera_until=17.)
    assert b.trial.phase != "done"


def test_neutral_hold_resets_on_missed_heartbeats_and_finishes_with_a_bound():
    b = setup()
    drive(b, 16.99, pose=finish_pose)
    b.trial.sent_at = 16.91
    assert b.trial.command(16.99, b.guard) == 0
    assert b.trial.neutral_from == 16.99
    b.trial.sent_at = b.trial.deadline + .58
    with pytest.raises(Stop, match="neutral interval incomplete"):
        b.trial._idle_complete(b.trial.deadline+.66, b.guard)


def test_response_timings_distinguish_control_from_delayed_feedback():
    # Timing and sample differences from the first supervised run. No raw
    # head pose history. The first two responses arrived after neutral.
    report = dict(
        active_time_ms_signed_pan_percent=[[5895,-3],[6023,-18],[14803,3],[14933,18],
                                           [16378,3],[16630,9]],
        neutral_after_active_ms=[6044,14955,16652],
        tracking=dict(control_enabled_ms=5468, steps=[
            dict(frames=2, settled_after_neutral_ms=duration) for duration in (346,316,336)]),
        base=dict(samples=[[t,0,0,0,v] for t,v in [
            (5867, 0), (5992, 0), (6070,19), (14769,25), (14878,24), (15000,3),
            (16269,-6), (16378,-6), (16493,-9)]]))
    assert response_timing(report) == dict(control_to_request_ms=427,
                                          request_to_heading_ms=[175,197,115])
    report["tracking"]["first_gesture_ms"] = 5423
    assert response_timing(report)["gesture_to_request_ms"] == 472
    report["neutral_after_active_ms"].pop()
    assert response_timing(report)["request_to_heading_ms"][-1] is None
    report["active_time_ms_signed_pan_percent"].clear()
    assert response_timing(report) == {}


def test_heading_timing_requires_a_recent_baseline_and_in_window_change():
    report = dict(
        active_time_ms_signed_pan_percent=[[200,3],[400,3],[490,3]],
        neutral_after_active_ms=[250,425,520],
        tracking=dict(steps=[dict(frames=1,settled_after_neutral_ms=100),
                             dict(frames=2,settled_after_neutral_ms=150)]),
        base=dict(samples=[[t,0,0,0,v] for t,v in [
            (20,90),(330,80),(399,75),(535,76),(680,70)]]))
    assert response_timing(report)["request_to_heading_ms"] == [None,None]
    report["base"]["samples"].insert(-1,[540,0,0,0,70])
    assert response_timing(report)["request_to_heading_ms"] == [None,140]


def test_first_gesture_and_deferral_are_diagnostic_only():
    b = setup()
    drive(b, 3., pose=lambda _: 0)
    cadence(b.trial, 2.81)
    drive(b, 3.32, pose=lambda _: 60)
    assert b.trial.deferred and not active(b)
    b.trial.radio_gap(3.234, 3.334)
    drive(b, pose=lambda _: 60)
    stats = b.trial.summary()
    assert 3000 < stats["first_gesture_ms"] <= stats["control_enabled_ms"]-40
    assert stats["first_deferral_span_ms"] > 0
    assert active(b) and all(t>3.334 for t,v in b.output if v)


def expired_before_control():
    # Preserve the final signed challenge and expiry from the 15:58 run.
    # Other poses, cameras and status reports, including recovery, are synthetic.
    b = setup()
    drive(b, 2.72, pose=lambda _: 0)
    b.trial.pose(2.7148, 0)
    drive(b, 2.86, dropout=lambda _: True, shared=True)
    assert b.guard.started and not b.guard.control_enabled and not b.output
    b.trial.check_input_age(2.8604)
    assert b.trial.prompt(2.8604) == "boundedCenter"
    return b


@pytest.mark.parametrize("sign", [-1, 1])
def test_passive_expiry_requires_new_challenge_center_and_deliberate_turn(sign):
    b = expired_before_control()
    trial = b.trial
    deadline, start = trial.deadline, trial.start
    # Late valid replies to challenges already in flight get no credit.
    for stamp in (2.81, 2.85, 2.8604):
        trial.pose(stamp, 60)
    assert trial.input_recheck.resumed is None and trial.last == 2.7148
    # The head turned while disconnected. Holding it cannot engage neutral.
    drive(b, 4.5, pose=lambda _: 60)
    assert trial.prompt(4.5) == "boundedCenter" and not b.output
    assert trial.input_recheck.resumed > 2.8604
    # Missing intervals cannot contribute time to the new hold.
    drive(b, 5.54, pose=lambda _: 0, dropout=lambda t: 4.94 < t < 5.04)
    assert trial.input_recheck.completed is None and not b.output
    drive(b, 5.9, pose=lambda _: 0)
    assert trial.input_recheck.completed > 5.54
    assert not trial.paused and trial.needs_input and not b.output
    assert trial.prompt(5.9) != "boundedCenter"
    drive(b, pose=lambda _: 60*sign)
    assert (trial.start,trial.deadline) == (start,deadline)
    assert trial.phase == "done" and trial.sides == [sign]
    assert all(t > 5.9 for t,_ in b.output)
    assert all(v == 0 for t,v in b.output[:6])
    assert active(b) and all(0 < v*sign <= 6 for v in active(b))
    stats = trial.summary()["disarmed_input_recheck"]
    assert stats["new_pictures"] >= 3 and stats["centered_ms"] >= 1000


def expired_during_baseline():
    # 18:39 run. Preserve the speed event, last body report and signed
    # challenge/expiry times. Other traffic and everything after expiry
    # are synthetic. The model ticks at 5 ms apart from the exact cutoff.
    b = setup()
    b.trial.pose(0., 0)
    drive(b, 2.685, pose=lambda _: 0, dropout=lambda t: t == 0)
    speed(b, 2.680, 1)
    drive(b, 3.17, pose=lambda _: 0)
    speed(b, 3.166, 0)
    b.guard.sample(MODE, dict(current_mode=1, sub_mode=0, is_locked=1, is_paused=0,
                              ego_active=0, manual_state_byte0=0), 3.166)
    drive(b, 3.175, pose=lambda _: 0)
    b.trial.pose(3.1746, 0)
    drive(b, 3.32, dropout=lambda _: True, shared=True)
    b.trial.tick(3.3218, b.guard)
    b.index += 1
    assert not b.guard.control_enabled and not b.output
    assert b.trial.prompt(3.3218) == "boundedCheck"
    assert b.trial.summary()["baseline_gap"] == dict(expired_ms=3322, resumed_ms=None)
    return b


def test_speed_baseline_gap_requires_all_checks_and_a_new_turn():
    b = expired_during_baseline()
    trial = b.trial
    end = trial.deadline
    for stamp in (3.29, 3.3218):
        trial.pose(stamp, 60)
    assert trial.last == 3.1746 and trial.baseline_gap.resumed is None
    drive(b, 4.9, pose=lambda _: 60)
    assert 3.3218 < trial.baseline_gap.resumed <= 3.4246
    assert trial.speed_check.settled_at >= b.guard.settled+1
    assert trial.speed_check.credit == 0 and trial.speed_check.completed is None
    drive(b, 6.15, pose=lambda _: 0)
    assert not b.output and trial.needs_input and not trial.paused
    assert trial.speed_check.completed > 5.9 and trial.speed_check.pictures >= 3
    drive(b, pose=lambda _: -60)
    assert trial.phase == "done" and trial.deadline == end
    assert trial.sides == [-1] and active(b) and all(v < 0 for v in active(b))
    assert b.output[0][0] > 6.15 and all(v == 0 for t,v in b.output[:6])


@pytest.mark.parametrize("fault,reason", [
    ("long","angle expired"), ("again","angle expired"), ("disarm","disarmed"),
    ("speed","Repeated body speed"), ("video","camera view"), ("mode","status expired"),
    ("loop","loop interrupted"), ("heading","Unexpected motion"), ("charging","Charging")])
def test_speed_baseline_gap_cannot_hide_faults(fault, reason):
    b = expired_during_baseline()
    with pytest.raises(Stop, match=reason):
        if fault == "disarm":
            b.trial.pose(3.3, None)
        if fault == "speed":
            speed(b, 3.324, -1)
        if fault == "video":
            b.guard.monitor.streak = 0
        if fault == "mode":
            b.guard.last[MODE] = 3.
        if fault == "loop":
            b.trial.tick(3.4, b.guard)
        if fault == "heading":
            b.angle -= 25
            speed(b, 3.324, 0)
        if fault == "charging":
            b.guard.sample(POWER, dict(soc=60, power_bits=3, abnormal_flags=0), 3.324)
        drive(b, pose=lambda _: 0,
              dropout=lambda t: fault == "long" or (fault == "again" and 3.45<t<3.65))
    assert not b.output and not b.guard.control_enabled


def test_gap_without_a_zero_after_speed_stops():
    b = setup()
    drive(b, 2.695, pose=lambda _: 0)
    speed(b, 2.694, -1)
    # Keep the pre-gap body and mode status in date, without a new zero.
    with pytest.raises(Stop, match="No zero speed"):
        drive(b, 2.85, dropout=lambda _: True, shared=True)
    assert not b.output


def test_baseline_gap_spends_the_only_recovery_even_after_a_settled_turn():
    b = expired_during_baseline()
    drive(b, 8., pose=lambda t: 0 if t < 5.5 else -60)
    assert b.trial.steps and b.trial._settled_after_speed_check(8.)
    with pytest.raises(Stop, match="angle expired"):
        drive(b, 8.2, dropout=lambda _: True)
    assert b.trial.recovery is None


def test_no_expiry_allowance_during_speed_center_hold():
    b = setup()
    drive(b, 2.685, pose=lambda _: 0)
    speed(b, 2.680, 1)
    drive(b, 4., pose=lambda _: 0)
    assert b.trial.speed_check.settled_at and b.trial.speed_check.completed is None
    with pytest.raises(Stop, match="angle expired"):
        drive(b, 4.2, dropout=lambda _: True)
    assert b.trial.baseline_gap is None and not b.output


def test_pending_intent_cannot_be_replayed_when_the_radio_returns():
    b = setup()
    pose = lambda t: min(60, max(0, round((t-2.1)*150)))
    while not b.trial.intent and b.index < 600:
        drive(b, (b.index+1)/200, pose=pose)
    assert b.trial.intent and not b.output
    stop = b.index/200 + .16
    drive(b, pose=pose, dropout=lambda t: t < stop)
    assert b.trial.phase == "done" and not b.output
    assert b.trial.input_recheck and b.trial.input_recheck.completed is None
    assert b.trial.intent is None and b.trial.control_ms is None


@pytest.mark.parametrize("fault,reason", [
    ("long","angle expired"), ("repeat","angle expired"), ("disarm","disarmed"),
    ("video","camera view"), ("status","status expired"), ("speed","base speed"),
    ("loop","loop interrupted"), ("charge","Charging"), ("heading","Unexpected motion")])
def test_new_challenge_cannot_hide_hardware_or_timing_faults(fault, reason):
    b = expired_before_control()
    with pytest.raises(Stop, match=reason):
        if fault == "disarm":
            b.trial.pose(2.85, None)
        if fault == "loop":
            b.trial.tick(2.94, b.guard)
        if fault == "status":
            b.guard.last[MODE] = 2.599
            b.trial.tick(2.861, b.guard)
        if fault == "speed":
            speed(b, 2.86, -1)
        if fault == "heading":
            b.angle -= 25
            speed(b, 2.86, 0)
        if fault == "charge":
            b.guard.sample(POWER, dict(soc=60, power_bits=3, abnormal_flags=0), 2.86)
        drive(b, pose=lambda _: 0,
              camera_until=2.72 if fault == "video" else 20.,
              dropout=lambda t: fault == "long" or (fault == "repeat" and 3.2<t<3.4))
    assert not b.output and not b.guard.control_enabled


@pytest.mark.parametrize("stage", ["setup","neutral","active","settled"])
def test_expiry_without_continuing_neutral_heartbeat_is_terminal(stage):
    b = setup()
    pose = lambda t: 60 if t >= 3 else 0
    if stage == "setup":
        drive(b, 1.5, pose=pose)
    elif stage == "settled":
        drive(b, 5., pose=pose)
        assert b.trial.steps
    else:
        while not (active(b) if stage == "active" else b.output) and b.index < 800:
            drive(b, (b.index+1)/200, pose=pose)
        assert b.guard.control_enabled and bool(active(b)) == (stage == "active")
    with pytest.raises(Stop, match="expired"):
        b.trial.check_input_age(b.trial.last+.1456)
    assert b.trial.input_recheck is None


def test_uninterrupted_command_age_limit_still_applies_during_movement():
    b = setup()
    while not active(b) and b.index < 800:
        drive(b, (b.index+1)/200, pose=lambda t: 60 if t >= 3 else 0)
    with pytest.raises(Stop, match="Motion input expired"):
        b.trial.check_input_age(b.trial.last+.111)
    assert b.trial.input_recheck is None


def test_unfinished_return_never_counts_as_settled():
    report = dict(end_timing=dict(response_pending=True),
                  active_time_ms_signed_pan_percent=[[8272, 3], [8293, 6]],
                  base=dict(samples=[[8268, 0, -12, -3, -837], [8369, 0, -12, -3, -838],
                                     [8449, 0, -12, -3, -856]]))
    timing = response_timing(report)
    assert timing["request_to_heading_ms"] == []
    assert timing["pending"]["first_change_ms"] == 177
    report["active_time_ms_signed_pan_percent"][1][1] = -6
    assert "pending" not in response_timing(report)


def interrupted_return():
    # Replay the last challenge and cutoff from 17:10. The 5 ms bench
    # approximates the simultaneous radio silence. Motor, head, feedback
    # and everything after cutoff are synthetic, not a hardware result.
    b = setup()
    drive(b, 8.505, pose=lambda t: -60 if 4.55 < t < 8.135 else 0)
    b.trial.pose(8.4924, 0)
    drive(b, 8.635, dropout=lambda _: True, shared=True)
    assert b.trial.active_cuts == 1 and b.trial.phase == "observe"
    assert b.trial.neutral_since == pytest.approx(8.58)
    b.trial.tick(8.6394, b.guard)
    b.index = 1728  # next bench tick at 8.640
    assert b.trial.prompt(8.64) == "boundedCenter"
    assert b.trial.recovery.resumed is None and b.guard.control_enabled
    return b


def test_return_recovers_after_settling_without_replaying_or_resetting_budgets():
    b = interrupted_return()
    trial = b.trial
    before = trial.total_units, trial.net_units, trial.deadline, b.guard.control_at
    drive(b, 9.8, pose=lambda _: 0)
    check = trial.recovery
    assert check.settled_at > check.resumed and check.completed is None
    assert len(trial.steps) == 2 and trial.position == -17
    drive(b, pose=lambda _: 0)
    assert trial.phase == "done" and trial.sides == [-1,1]
    assert check.completed >= check.settled_at+1. and check.pictures >= 3
    assert all(value == 0 for t,value in b.output if t >= 8.58)
    assert before == (trial.total_units, trial.net_units, trial.deadline, b.guard.control_at)


def test_held_turn_and_small_drift_after_neutral_cannot_restart_motion():
    b = interrupted_return()
    drive(b, 10.5, pose=lambda _: 60)
    assert b.trial.recovery.completed is None and b.trial.paused
    drive(b, 11.55, pose=lambda _: 19, dropout=lambda t: 11 < t < 11.1)
    assert b.trial.recovery.completed is None
    drive(b, 12, pose=lambda _: 19)
    assert b.trial.recovery.completed and b.trial.needs_input and not b.trial.paused
    drive(b, 13, pose=lambda _: 25)
    assert b.trial.sides == [-1,1]
    drive(b, pose=lambda _: 45)
    assert b.trial.sides == [-1,1,1] and b.trial.phase == "done"


def test_neutral_after_settled_pan_also_requires_new_turn():
    b = setup()
    drive(b, 5, pose=lambda t: 60 if t >= 3 else 0)
    assert b.trial.steps and b.trial.phase == "tracking"
    drive(b, pose=lambda _: 0, dropout=lambda t: t < 5.18)
    assert b.trial.recovery.completed and b.trial.sides == [1]
    assert b.trial.phase == "done" and all(v == 0 for t,v in b.output if t >= 5)


def after_speed_and_two_turns():
    # 18:34 run: actual speed-event and challenge timestamps, synthetic
    # headset gestures, status, motor responses and subsequent traffic.
    b = setup()
    drive(b, 3.885, pose=lambda _: 0)
    speed(b, 3.884, -1)
    drive(b, 12.045, pose=lambda t: 0 if t < 9.038 else -50 if t < 10.94 else 30)
    assert b.trial.speed_check.completed < b.guard.control_at
    assert len(b.trial.steps) == 2 and b.trial.sides == [-1, 1]
    b.trial.pose(12.0415, 30)
    drive(b, 12.19, dropout=lambda _: True, shared=True)
    assert b.trial.neutral_from <= 12.1873-.550
    return b


def test_completed_speed_check_then_neutral_expiry_without_replay():
    b = after_speed_and_two_turns()
    trial = b.trial
    saved = trial.total_units, trial.net_units, trial.deadline, b.guard.control_at
    trial.tick(12.1873, b.guard)
    assert trial.recovery and trial.prompt(12.19) == "boundedCenter"
    trial.pose(12.16, 0)  # Already in flight at expiry.
    assert trial.recovery.resumed is None
    drive(b, 13.5, pose=lambda _: 30)
    assert trial.recovery.completed is None
    drive(b, 14.8, pose=lambda _: 0)
    assert trial.recovery.completed and trial.recovery.credit >= 1.
    assert trial.recovery.pictures >= 3 and trial.needs_input
    assert b.guard.recheck_at == 3.884
    assert saved == (trial.total_units, trial.net_units, trial.deadline, b.guard.control_at)
    assert all(v == 0 for t,v in b.output if t >= 12.04)
    drive(b, pose=lambda _: -40)
    assert trial.phase == "done" and trial.sides == [-1, 1, -1]
    assert all(t >= 14.8 and t < saved[2] for t,v in b.output if t >= 12.04 and v)


@pytest.mark.parametrize("fault", ["pending","short","missed","unsettled","no gesture","unfinished"])
def test_post_speed_expiry_requires_full_settled_neutral(fault):
    b = after_speed_and_two_turns()
    trial = b.trial
    if fault == "pending":
        trial.neutral_since = trial.neutral_from
        trial.phase = "observe"
    if fault == "short":
        trial.neutral_from = 12.1873-.549
    if fault == "missed":
        trial.sent_at = 12.12
    if fault == "unsettled":
        trial.steps.pop()
    if fault == "no gesture":
        trial.sides.clear()
        trial.steps.clear()
        trial.control_ms = trial.sent_at = None
    if fault == "unfinished":
        trial.speed_check.completed = None
    with pytest.raises(Stop, match="angle expired"):
        trial.tick(12.1873, b.guard)
    assert trial.recovery is None and trial.input_recheck is None


@pytest.mark.parametrize("fault,why", [("repeat","angle expired"), ("speed","Body velocity"),
                                      ("status","status expired"), ("long","angle expired"),
                                      ("camera","camera view"), ("stop","disarmed")])
def test_post_speed_recovery_still_fails_closed(fault, why):
    b = after_speed_and_two_turns()
    b.trial.tick(12.1873, b.guard)
    with pytest.raises(Stop, match=why):
        if fault == "speed":
            speed(b, 12.188, -1)
        if fault == "stop":
            b.trial.pose(12.189, None)
        if fault == "status":
            b.guard.last[ROBOT] = 11.969
        drive(b, pose=lambda _: 0, camera_until=12.04 if fault == "camera" else 20.,
              dropout=lambda t: fault == "long" or (fault == "repeat" and 14<t<14.2)
              or (fault == "status" and t < 12.24), shared=fault == "status")
    assert all(v == 0 for t,v in b.output if t >= 12.04)


@pytest.mark.parametrize("fault,reason", [
    ("long","angle expired"), ("repeat","angle expired"), ("disarm","disarmed"),
    ("video","camera view"), ("status","status expired"), ("speed","Body velocity"),
    ("loop","loop interrupted"), ("charge","Charging"), ("heartbeat","Neutral interrupted"),
    ("reverse","opposite direction"), ("unsettled","No settled head response")])
def test_neutral_recovery_never_hides_a_fault(fault, reason):
    b = interrupted_return()
    with pytest.raises(Stop, match=reason):
        if fault == "disarm":
            b.trial.pose(8.63, None)
        if fault == "loop":
            b.trial.tick(8.72, b.guard)
        if fault == "status":
            b.guard.last[MODE] = 8.3
        if fault == "speed":
            speed(b, 8.64, 1)
        if fault == "charge":
            b.guard.sample(POWER, dict(soc=60, power_bits=3, abnormal_flags=0), 8.64)
        if fault == "heartbeat":
            b.trial.sent_at = 8.58
        if fault == "reverse":
            b.angle = b.trial.baseline+10
        if fault == "unsettled":
            while b.index < 1880:
                b.angle += 5 if b.index % 40 else -5
                drive(b, (b.index+20)/200, pose=lambda _: 0)
        drive(b, pose=lambda _: 0, camera_until=8.5 if fault == "video" else 20.,
              dropout=lambda t: fault == "long" or (fault == "repeat" and 10.2<t<10.4))
    assert all(value == 0 for t,value in b.output if t >= 8.58)
