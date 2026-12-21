"""Local timing, physical output limits and interruption tests. No sockets."""
from types import SimpleNamespace
import pytest

pytest.importorskip("nebi")

from benibridge import folded_pan
from benibridge.feedback import ROBOT
from benibridge.pan_monitor import Monitor
from benibridge.pan_reverse import LiveTurns, OpeningTimeout
from benibridge.pan_smooth import SmoothGuard
from benibridge.pan_trial import Stop
from test_pan_tracking import Bench, movement
from test_folded_pan import BODY, KEY, SID, PEER


def setup():
    b = Bench()
    b.guard = SmoothGuard(Monitor())
    b.trial = LiveTurns()
    return b


def drive(b, seconds=19, *, lag=.095, gain=1., pose=movement, dropout=lambda t: False,
          camera_until=20, first_frames=None, shared=False):
    sock = SimpleNamespace(sendto=lambda *_: None)
    peer = SimpleNamespace(sid=SID, peer=PEER, key=KEY)
    monitor = b.guard.monitor
    while b.index < round(seconds*200) and b.trial.phase != "done":
        i = b.index
        t = i/200
        if (i % 8 == 0 and t < camera_until and (not shared or not dropout(t))
                and (first_frames is None or monitor.number < first_frames)):
            monitor.send(sock, peer, t-.055, b"frame", t)
            monitor.receipt(monitor.number, t)
        if i % 3 == 0 and not dropout(t):
            b.trial.check_input_age(t)
            b.trial.pose(t-.007, pose(t))
        b.run((i+1)/200, pose=False, gain=gain, lag=lag, skip=dropout if shared else None)


def active(b):
    return [v for t, v in b.output if v]


@pytest.mark.parametrize("lag", [.055,.095,.155])
@pytest.mark.parametrize("gain", [11/18,17/18,1.,23/18,25/18])
def test_regular_center_interruptions_exclude_missing_time(lag,gain):
    b = setup()
    gaps = lambda t: 5.95 <= t < 8 and (t-6.25) % .525 < .095
    drive(b, 7.16, lag=lag, gain=gain, dropout=gaps)
    assert b.trial.stage == "center" and 0 < b.trial.credit < 1
    assert active(b) == [6]*3
    drive(b, lag=lag, gain=gain, dropout=gaps)
    assert active(b) == [6]*3 + [-6]*3
    result = b.trial.summary()
    assert result["comparable"] and result["center_gaps"] >= 2
    assert 1000 <= result["center_credit_ms"] < 1500
    assert b.trial.prompt(19) == "liveDone"


def test_neutral_gaps_and_out_of_band_reset():
    b = setup()
    drive(b, 6.75)
    assert .35 < b.trial.credit < .45
    drive(b, 6.9, pose=lambda _: 22)
    assert b.trial.credit == 0
    drive(b, pose=lambda t: 0 if t < 7.55 else max(-60, round((7.55-t)*400)))
    assert active(b) == [6]*3


def test_no_arming_on_two_frames_and_no_motion_on_camera_loss():
    b = setup()
    with pytest.raises(Stop, match="No stable"):
        drive(b, first_frames=2)
    assert not b.output
    b = setup()
    with pytest.raises(Stop, match="camera view"):
        drive(b, camera_until=5)
    assert active(b) == [6]*3


def test_late_pose_never_restarts_movement():
    b = setup()
    while not active(b) and b.index < 900:
        drive(b, (b.index+1)/200)
    assert active(b) == [6]
    # Even if the next fresh pose arrives before the command tick, retain the cut.
    trial = b.trial
    trial.check_input_age(trial.last+.080)
    trial.pose(trial.last+.081, 60)
    assert trial.paused and trial.active_cuts == 1
    assert trial._rate(trial.last, b.guard) == 0
    assert trial.ending and not trial.resume and trial.stage == "finish"


def test_long_gap_never_rearmed_and_no_automatic_left():
    b = setup()
    with pytest.raises(Stop, match="expired"):
        drive(b, dropout=lambda t: 6.6 < t < 6.85)
    assert active(b) == [6]*3
    b = setup()
    drive(b, pose=lambda t: movement(t) if t < 7 else 0)
    assert active(b) == [6]*3 and not b.trial.summary()["comparable"]


def test_first_nonzero_base_report_still_stops():
    b = setup()
    drive(b, 5)
    b.guard.sample(ROBOT, dict(BODY, velocity=1), 5.)
    with pytest.raises(Stop, match="Body velocity"):
        drive(b, 6)
    assert active(b) == [6]*3


@pytest.mark.parametrize("word", ["LIVE", "VIEW", "REVERSE", ""])
def test_no_implicit_arming(monkeypatch, tmp_path, word):
    monkeypatch.setattr(folded_pan, "load_key", lambda: KEY)
    monkeypatch.setattr("builtins.input", lambda _: word)
    monkeypatch.setattr(folded_pan.pilot, "hotspot_address", lambda: pytest.fail("network access"))
    with pytest.raises(Stop, match="Cancelled"):
        folded_pan.run(tmp_path, turns=True)


@pytest.mark.parametrize("shared", [False, True])
def test_recurring_input_blackout_at_all_5ms_offsets(shared):
    # Withhold incoming samples only. This does not model packet delivery to Beni.
    for offset in range(105):
        b = setup()
        drive(b, dropout=lambda t: (t+offset*.005) % .525 < .095, shared=shared)
        assert b.trial.summary()["comparable"], offset
        assert active(b) == [6]*3 + [-6]*3
        assert b.trial.gap_count and b.trial.center_gaps
        assert all(not v or t-b.trial.start < 17 for t, v in b.output)


def test_mixed_modes_and_missing_monitor_rejected(tmp_path):
    with pytest.raises(ValueError):
        folded_pan.run(tmp_path, turns=True, live=True)
    with pytest.raises(Stop, match="configuration"):
        LiveTurns().tick(0, SmoothGuard())


@pytest.mark.parametrize("automatic", [False, True])
def test_launcher_wires_one_monitor_and_30fps(monkeypatch, tmp_path, capsys, automatic):
    from contextlib import nullcontext
    from benibridge import pan_video, check_camera_handoff
    import json

    class Socket:
        def bind(self, address): pass
        def connect(self, address): pass
        def setblocking(self, enabled): pass

    def session(head, robot, identity, runtime, handset, trial, guard, report, *, video, cue, display, sight):
        assert isinstance(sight, folded_pan.SightCheck)
        assert trial.automatic_only is automatic
        assert "6-digit code" in display
        assert isinstance(trial, LiveTurns)
        assert trial.prompt(0) == "liveWait"
        assert handset.monitor is guard.monitor and guard.monitor is not None
        assert video.period_ns == 33_333_334 and video.startup
        assert cue == "cues"
        report["tracking"] = trial.summary()
        report["sent"] = dict(left=0, right=0, neutral=0)

    monkeypatch.setattr(folded_pan, "session", session)
    monkeypatch.setattr(folded_pan, "load_key", lambda: b"z"*32)
    monkeypatch.setattr("builtins.input", lambda _: "TURNS AUTO" if automatic else "TURNS")
    waits = []
    monkeypatch.setattr(check_camera_handoff, "standing_nod_open", lambda: False)
    monkeypatch.setattr(check_camera_handoff.time, "sleep", waits.append)
    monkeypatch.setattr(folded_pan.pilot, "route_source", lambda *_: "192.168.7.19")
    monkeypatch.setattr(folded_pan.paired, "load_pair", lambda *_: ())
    monkeypatch.setattr(folded_pan, "ReverseCue", lambda: nullcontext("cues"))
    monkeypatch.setattr(folded_pan.socket, "socket", lambda *_: nullcontext(Socket()))
    monkeypatch.setattr(pan_video, "PanVideo", lambda *_: SimpleNamespace(close=lambda: None))
    folded_pan.run(tmp_path, turns=True)
    output = capsys.readouterr().out
    assert "6-digit code" not in output and "five seconds of changing video in Pilot" in output
    assert waits == [1]*5
    saved = next(tmp_path.glob("Beni-pan-turns-*.json")).read_text()
    assert "6-digit code" not in saved
    report = json.loads(saved)
    assert report["result"] == "neutral only"
    assert report["picture_shifts"] == {}
    assert report["route_checks"][0]["ready"]
    assert report["tracking"]["mode"] == "live-turns"


def test_late_startup_reply_requires_fresh_picture_and_full_new_hold():
    b = setup()
    # Last good angle around 0.87 s. The next one is 165 ms later.
    gap = lambda t: .88 <= t < 1.04
    drive(b, 1.03, dropout=gap, shared=True)
    assert b.trial.expired_at is not None
    assert b.guard.monitor.streak == 0 and not b.guard.started and not b.output
    origin = b.trial.start
    # A delayed answer to an old challenge cannot clear the restart.
    b.trial.pose(1.0, 0)
    assert b.trial.expired_at is not None
    drive(b, 3.04, pose=lambda t: 0, dropout=gap, shared=True)
    assert b.trial.expired_at is None and b.trial.start == origin
    assert b.trial.phase == "center" and not b.output
    drive(b, pose=lambda t: movement(t-1), dropout=gap, shared=True)
    assert b.trial.summary()["setup_resets"] == 1
    assert b.trial.summary()["comparable"]
    assert b.output[0][0] >= 3.1 and active(b) == [6]*3 + [-6]*3


@pytest.mark.parametrize("fault", ["lost", "disarm", "turn", "frozen", "loop", "speed_fault"])
def test_expired_opening_checks_still_stop(fault):
    b = setup()
    drive(b, 1.03, dropout=lambda t: t >= .88)
    assert b.trial.expired_at is not None
    with pytest.raises(Stop):
        if fault == "lost":
            drive(b, 1.2, dropout=lambda _: True)
        elif fault == "disarm":
            b.trial.pose(1.04, None)
        elif fault == "turn":
            b.trial.pose(1.04, 50)
        elif fault == "frozen":
            drive(b, 10, camera_until=1.03, pose=lambda t: 0)
        elif fault == "loop":
            b.trial.tick(1.11, b.guard)
        else:
            b.guard.sample(ROBOT, dict(BODY, velocity=7), 1.031)
            b.trial.tick(1.032, b.guard)
    assert not b.output and not b.guard.started


def test_gap_after_arming_before_first_turn_is_terminal():
    b = setup()
    with pytest.raises(Stop, match="expired"):
        drive(b, 3, dropout=lambda t: 2.2 < t < 2.37)
    assert b.guard.started and not active(b)
    assert not b.trial.setup_resets


def test_repeated_gaps_never_extend_setup():
    b = setup()
    with pytest.raises(Stop, match="nine seconds"):
        drive(b, pose=lambda t: 0, dropout=lambda t: .42 <= t % 1 < .59)
    assert b.trial.setup_resets > 1 and not b.output


def test_quarter_second_startup_gap_without_video_never_arms():
    b = setup()
    with pytest.raises(Stop, match="Headset angle expired"):
        drive(b, 2.6, camera_until=0, dropout=lambda t: t >= 2.22, shared=True)
    assert b.trial.setup_resets == 1 and b.trial.phase == "check"
    assert not b.output and not b.guard.started


def test_local_decodes_are_distinct_recent_and_cannot_arm():
    from test_folded_pan import status
    b = setup()
    guard = b.guard
    guard.body_trace = []
    gate = folded_pan.CameraFirst(0.)
    link = SimpleNamespace(ready=True, preview=SimpleNamespace(auth_at=0., key_pictures=0),
                           warm_camera=lambda _: None, camera={"segments": 10})

    def push(t, source):
        return gate.poll(link, SimpleNamespace(poll=lambda: (source, b"jpeg")), t)

    for t, source in [(.20, .01), (.21, .22), (.22, .20), (.23, .20), (.24, .19)]:
        assert not push(t, source)
    assert gate.count == 1
    assert not push(.55, .54)  # too far apart for the first picture to count
    assert not push(.60, .59)
    assert push(.65, .64)
    assert not push(.70, .69)
    assert gate.summary() == dict(local_frames=4, code_shown=True, ready_ms=650)
    status(guard, .72)
    assert guard.readings and guard.settled and guard.body_trace
    assert guard.monitor.number == 0 and not guard.started
    gate.begin(guard, .73)
    assert guard.settled is None and not guard.readings and not guard.body_trace
    assert guard.monitor.setup_after == .73 and not guard.monitor.fresh(.73)
    assert not guard.ready(.73)
    with pytest.raises(Stop, match="Fresh camera"):
        gate.begin(guard, .90)
    with pytest.raises(Stop, match="Camera stopped"):
        push(1.22, 1.21)


@pytest.mark.parametrize("segments,reason", [
    (0, "No camera data"), (22, "No sustained decoded")])
def test_live_session_no_decode_no_code_or_control(monkeypatch, capsys, segments, reason):
    from test_folded_pan import packet
    from benibridge.camera_stats import CameraStats
    b = setup()
    now = 1.
    closed = []
    link = SimpleNamespace(
        ready=True, preview=SimpleNamespace(auth_at=now),
        warm_camera=lambda _: None, camera={"segments": segments},
        close=lambda: closed.append(True), camera_stats=CameraStats(),
        core=SimpleNamespace(ucp=SimpleNamespace(flag_counts={}, st={}, rx_hold=[])),
        sent={-1: 0, 0: 0, 1: 0}, active_packets=[], neutral_edges=[])
    monkeypatch.setattr(folded_pan, "FoldedLink", lambda *a, **kw: link)
    monkeypatch.setattr(folded_pan, "ArrivalClock", lambda _: None)
    monkeypatch.setattr(folded_pan, "time", SimpleNamespace(monotonic=lambda: now))
    head = SimpleNamespace(recvfrom=lambda _: (packet("hello"), PEER))

    def select(*args):
        nonlocal now
        now += .02
        return [head], [], []

    monkeypatch.setattr(folded_pan, "select", SimpleNamespace(select=select))
    video = SimpleNamespace(poll=lambda: None, summary=lambda: {}, period_ns=33_333_334)
    handset = folded_pan.Headset(KEY, tracking=True, smooth=True, monitor=b.guard.monitor)
    report = {}
    with pytest.raises(Stop, match=reason):
        folded_pan.session(head, SimpleNamespace(send=None), None, (), handset, b.trial,
                           b.guard, report, video=video, display="private-code")
    assert "private-code" not in capsys.readouterr().out and "private-code" not in str(report)
    assert closed == [True] and 9 <= now < 9.03
    assert report["camera_first"] == dict(code_shown=False, local_frames=0, ready_ms=None)
    assert not report["headset_connected"] and not report["begin_received"]
    assert report["monitor"]["submitted"] == 0 and not any(report["sent"].values())


@pytest.mark.parametrize("bounded,burst", [(False, False), (True, False), (True, True)])
def test_live_session_forwards_only_new_sources_after_begin(monkeypatch, capsys, bounded, burst):
    from test_folded_pan import packet
    from benibridge.camera_stats import CameraStats
    b = setup()
    now = 1.
    if bounded:
        b.trial = folded_pan.BoundedTrial()
        b.guard = folded_pan.BoundedGuard(Monitor())
        handset = folded_pan.BoundedPeer(KEY, b.guard.monitor)
    else:
        handset = folded_pan.Headset(KEY, tracking=True, smooth=True, monitor=b.guard.monitor)
    sent, closed, incoming = [], [], []
    link = SimpleNamespace(
        ready=True, preview=SimpleNamespace(auth_at=now, key_pictures=0),
        warm_camera=lambda _: None, camera={"segments": 17}, update=lambda *_: None,
        close=lambda: closed.append(True), camera_stats=CameraStats(),
        core=SimpleNamespace(ucp=SimpleNamespace(flag_counts={}, st={}, rx_hold=[])),
        sent={-1: 0, 0: 0, 1: 0}, active_packets=[], neutral_edges=[])
    monkeypatch.setattr(folded_pan, "FoldedLink", lambda *a, **kw: link)
    monkeypatch.setattr(folded_pan, "ArrivalClock", lambda _: None)
    monkeypatch.setattr(folded_pan, "time", SimpleNamespace(monotonic=lambda: now))

    def send(data, peer):
        assert peer == PEER
        if data.startswith(b"bpv1"):
            assert b.trial.start is not None
            sent.append(data[12:-32])
        else:
            _, _, _, index, token, _ = data[:-32].decode().split()
            value = "wait" if now < 1.3 else "0"
            incoming.append(packet(f"pose {index} {token} {handset.prefix}{value}:{len(sent)}"))

    head = SimpleNamespace(recvfrom=lambda _: (incoming.pop(0), PEER),
                           getsockname=lambda: ("192.168.7.19", 1), sendto=send)

    def select(*args):
        nonlocal now
        now = round(now+.02, 3)
        assert now < 2.
        if now == 1.12:
            incoming.append(packet("hello"))
        if len(sent) == 5:
            incoming[:] = [packet("stop")]
        return [head] if incoming else [], [], []

    def poll():
        if b.guard.monitor.setup_after is not None or now <= 1.08:
            assert not video.passive_bursts
        elif now >= 1.12:
            assert video.passive_bursts is bounded
        before = b.guard.monitor.setup_after is None or now-.03 <= b.guard.monitor.setup_after
        return now-.03, b"old" if before else b"new"

    def finish(source):
        assert bounded and video.passive_bursts and b.trial.start is not None
        assert source == now-.03
        video.passive_bursts = False
        return not burst

    monkeypatch.setattr(folded_pan, "select", SimpleNamespace(select=select))
    video = SimpleNamespace(poll=poll, summary=lambda: {}, period_ns=33_333_334,
                            passive_bursts=False, finish_code_wait=finish)
    report = {}
    with pytest.raises(Stop, match="Camera burst unresolved" if burst else "Stopped by headset"):
        folded_pan.session(head, SimpleNamespace(send=None), None, (), handset, b.trial,
                           b.guard, report, video=video, display="private-code")
    assert capsys.readouterr().out.count("private-code") == 1 and "private-code" not in str(report)
    assert closed == [True] and report["camera_first"]["code_shown"] and report["begin_received"]
    assert not video.passive_bursts
    if burst:
        assert not sent and b.guard.monitor.setup_after is None
    else:
        assert sent == [b"new"]*5 and report["monitor"]["receipts"] == 3
    assert not b.guard.started and not any(report["sent"].values())

def test_turns_standing_nod_blocks_before_owner_or_headset(monkeypatch, tmp_path):
    from benibridge import check_camera_handoff
    monkeypatch.setattr(folded_pan, "load_key", lambda: KEY)
    monkeypatch.setattr(check_camera_handoff, "standing_nod_open", lambda: True)
    monkeypatch.setattr(folded_pan.paired, "load_pair", lambda *_: pytest.fail("owner session"))
    monkeypatch.setattr(folded_pan.socket, "socket", lambda *_: pytest.fail("socket opened"))
    answers = iter(["TURNS", ""])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    with pytest.raises(Stop, match="Standing Nod or Standing Follow open"):
        folded_pan.run(tmp_path, turns=True)
    assert not list(tmp_path.iterdir())


def silent_report():
    return dict(sent=dict(left=0, right=0, neutral=0), begin_received=False, headset_connected=False,
                status_fault=None, camera_first=dict(local_frames=0, code_shown=False),
                camera_startup=dict(segments=0, preview_requested=True, preview_reply=0),
                camera_transport=dict(power_samples=9, video_headers=0, rc_hb_tx=0,
                                      queued=0, charging_samples=0, delivery_errors=0))


def test_only_clean_silence_before_code_can_offer_handoff():
    assert folded_pan.can_offer_handoff(silent_report())
    for key, field, value in [
        ("camera_startup","preview_reply", None), ("camera_startup","preview_reply", 1),
        ("camera_startup","segments", 1), ("camera_first","code_shown", True),
        ("camera_first","local_frames", 1), ("camera_transport","delivery_errors", 1),
        ("camera_transport","video_headers", 1), ("camera_transport","queued", 1),
        ("camera_transport","rc_hb_tx", 1), ("camera_transport","charging_samples", 1),
        ("camera_transport","power_samples", 0), ("sent","neutral", 1), ("sent","right", 1)
    ]:
        row = silent_report()
        row[key][field] = value
        assert not folded_pan.can_offer_handoff(row)
    for key in ("begin_received","status_fault","headset_connected"):
        row = silent_report()
        row[key] = True
        assert not folded_pan.can_offer_handoff(row)
    assert not folded_pan.can_offer_handoff({})


def opening_report():
    row = silent_report()
    row.update(begin_received=True, headset_connected=True, last_phase="check",
               active_time_ms_signed_pan_percent=[], robot_silence_at_stop_ms=245.2,
               base=dict(samples=[[24, 0, -5, 0, -1632]], speed_events=[]),
               pose_timing=dict(final_angle_age_ms=253.4),
               camera_first=dict(local_frames=913, code_shown=True),
               camera_startup=dict(segments=6117, preview_requested=False, preview_reply=None),
               monitor=dict(receipts=29, decoded=2192))
    row["camera_transport"].update(video_headers=6117, ranges_raw={})
    return row


def test_shared_startup_timeout_ends_session_before_any_output():
    b = setup()
    # Approximate the three simultaneous interruptions in the live report.
    gaps = lambda t: .255 <= t < .359 or .791 <= t < .88 or t >= 1.287
    with pytest.raises(OpeningTimeout, match="Headset angle expired"):
        drive(b, 1.6, dropout=gaps, shared=True, pose=lambda _: 0)
    assert 1.52 < b.index/200 < 1.55
    assert not b.output and not b.guard.started and b.trial.setup_resets == 1


def test_short_gap_discards_readings_until_new_pose():
    b = setup()
    drive(b, 1.11, dropout=lambda t: t >= .88, pose=lambda _: 0)
    assert b.trial.expired_at is not None and b.guard.readings
    drive(b, 1.12, pose=lambda _: 0)
    assert b.trial.expired_at is None and not b.guard.readings
    assert b.guard.settled is None and not b.guard.monitor.streak
    assert not b.guard.started and not b.output


def test_opening_restart_requires_clean_report_and_shared_outage():
    assert folded_pan.can_restart_opening(opening_report())
    assert not folded_pan.can_restart_opening({})
    for key, value in dict(begin_received=False, headset_connected=False, last_phase="tracking",
                           active_time_ms_signed_pan_percent=[[2, 18]], status_fault="speed",
                           robot_silence_at_stop_ms=50).items():
        assert not folded_pan.can_restart_opening(dict(opening_report(), **{key: value}))
    for key, field, value in [
        ("monitor", "receipts", 2), ("base", "speed_events", [1]), ("base", "samples", []),
        ("sent", "neutral", 1), ("sent", "left", 1), ("sent", "right", 1),
        ("camera_transport", "rc_hb_tx", 1), ("camera_transport", "delivery_errors", 1),
        ("camera_transport", "queued", 1), ("camera_transport", "charging_samples", 1),
        ("camera_transport", "power_samples", 0)
    ]:
        row = opening_report()
        row[key][field] = value
        assert not folded_pan.can_restart_opening(row)


@pytest.mark.parametrize("opening", [False, True])
def test_one_new_confirmation_only_after_cleanup(monkeypatch, tmp_path, opening):
    from contextlib import nullcontext
    from benibridge import pan_video, check_camera_handoff
    events = []
    class Socket:
        def bind(self, address): pass
        def connect(self, address): pass
        def setblocking(self, enabled): pass

    def session(head, robot, identity, runtime, handset, trial, guard, report, **kwargs):
        assert not guard.started and trial.start is None and handset.peer is None
        events.append("handoff" if trial.automatic_only else "first")
        report.update(silent_report(), tracking=trial.summary(), monitor=dict(
            receipts=0, decoded=0), result="unused")
        report["camera_transport"]["ranges_raw"] = {}
        if opening:
            report.update(opening_report())
            raise OpeningTimeout("Headset angle expired")
        raise folded_pan.SilentCamera("No camera data")

    monkeypatch.setattr(folded_pan, "session", session)
    monkeypatch.setattr(folded_pan, "load_key", lambda: b"z"*32)
    monkeypatch.setattr("builtins.input", lambda _: events.append("prompt") or "TURNS")
    monkeypatch.setattr(check_camera_handoff, "wait_for_route",
                        lambda *_: events.append("check") or "192.168.7.19")
    monkeypatch.setattr(folded_pan.paired, "load_pair", lambda *_: ())
    monkeypatch.setattr(folded_pan, "ReverseCue", lambda: nullcontext("cues"))
    monkeypatch.setattr(folded_pan.socket, "socket", lambda *_: nullcontext(Socket()))
    monkeypatch.setattr(pan_video, "PanVideo", lambda *_: SimpleNamespace(close=lambda: events.append("closed")))
    names = iter(["one.json", "two.json"])
    monkeypatch.setattr(folded_pan.time, "strftime", lambda *_: next(names))
    with pytest.raises(OpeningTimeout if opening else folded_pan.SilentCamera):
        folded_pan.live_turns(tmp_path)
    assert events == ["prompt", "check", "first", "closed", "prompt", "check", "handoff", "closed"]
    assert len(list(tmp_path.iterdir())) == 2


@pytest.mark.parametrize("stop", [Stop("Stopped by headset"), Stop("Headset angle expired"),
                                  Stop("Stopped in Terminal"), OpeningTimeout("Headset angle expired")])
def test_normal_stops_never_reprompt(monkeypatch, tmp_path, stop):
    calls = []
    def run(*args, **kwargs):
        calls.append(kwargs)
        raise stop
    monkeypatch.setattr(folded_pan, "run", run)
    with pytest.raises(Stop):
        folded_pan.live_turns(tmp_path)
    assert calls == [dict(turns=True)]


def test_handoff_leaves_preview_mode_untouched():
    calls = []
    core = SimpleNamespace(query_video=lambda: calls.append("status") or 7, reply=lambda *_: None,
                           key_picture=lambda: calls.append("key"))
    preview = folded_pan.paired.PreviewStartup(core)
    preview.auth_at = 0
    for now in (0, 1.2, 4., 7.9):
        preview.start_preview(now, allow_start=False)
    assert calls == ["status"]
    preview.segments[1] = 1
    preview.start_preview(7.91, allow_start=False)
    assert calls == ["status", "key"]
    assert preview.start_seq is None and not preview.stop_owed
