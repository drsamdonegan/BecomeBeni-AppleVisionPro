"""BecomeBeni's supervised run: reconnects, rejoins, away, and the two ends, on PRACTICE's stand-in
over real UDP on this Mac. No robot."""
import threading
import time

import pytest

pytest.importorskip("nebi")

from benibridge import fake_headset as fh, fpv_practice as fp, fpv_supervisor as fs
from benibridge import standing_fpv as fpv
from test_standing_nod import runtime  # noqa: F401

BASE = bytes(range(32))


def start(tmp_path, answer="FPV PRACTICE", away=600., retry=.5, host="127.0.0.1"):
    view = fp.PracticeView(tmp_path, recording=None)
    box = {}
    ready = threading.Event()

    def started(sup, head):
        box["sup"], box["port"] = sup, head.getsockname()[1]
        ready.set()

    def go():
        try:
            box["result"] = fs.run_supervised(tmp_path, view, BASE, answer, keys=None, port=0,
                                              away=away, retry=retry, accept=lambda ip, own: True,
                                              advertise=False, started=started)
        except Exception as exc:          # surfaced by the test
            box["error"] = exc
            ready.set()
    thread = threading.Thread(target=go, daemon=True)
    thread.start()
    assert ready.wait(10), box
    assert "error" not in box, box.get("error")
    head = fh.FakeHeadset(b"", host, port=box["port"], bind=host, base=BASE)
    return view, box, head, thread


def until(head, cond, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        head.pump(.05)
        if cond():
            return True
    return False


def test_classify_names_each_ending():
    assert fs.classify("Stopped by headset") == "end"
    assert fs.classify("Stopped in Terminal") == "end"
    assert fs.classify("Body status missing or late") == "lost"
    assert fs.classify("Owner authentication timed out") == "lost"
    assert fs.classify("Beni is not standing (state 1)") == "folded"
    assert fs.classify("Body reports a fault") == "fault"
    assert fs.classify("Unexpected control state") == "fatal"
    assert fs.classify("Headset away") == "away"


def test_a_hello_needs_the_base_key_and_a_fresh_nonce():
    h = fpv.FpvHeadset(b"x"*32, base=BASE)
    body = b"pan2 hello 12345678-1234-1234-1234-123456789abc " + b"a"*32
    import hmac
    good = body + hmac.digest(BASE, body, "sha256")
    assert h.read(body + hmac.digest(b"y"*32, body, "sha256"), ("10.0.0.2", 5), 1.) is None
    assert h.peer is None
    h.read(good, ("10.0.0.2", 5), 1.)
    assert h.peer == ("10.0.0.2", 5) and len(h.outbox) == 1
    key = h.key
    h.read(good, ("10.0.0.9", 7), 2.)                           # a replay: ignored
    assert h.peer == ("10.0.0.2", 5) and h.key == key


def test_the_run_survives_beni_lost_a_rejoin_and_away_and_ends_only_on_stop(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, "FPV PRACTICE LOSE=3@6", away=4.)
    try:
        head.hello()
        assert until(head, lambda: head.welcomed and "fpvFollow" in head.phases, 15), head.phases
        sup = box["sup"]
        # the stand-in Beni is lost for 3 s at 6 s: the headset hears it, then FPV comes back
        assert until(head, lambda: any(s[0] == "beniLost" for s in head.states), 12), head.states
        follows = len([s for s in sup.segments])
        assert until(head, lambda: len(sup.segments) >= follows and head.states[-1][0] == "running", 15), \
            head.states
        assert view.refused, "an owner session was tried while the stand-in was away"
        # the app rejoins from a new address mid-follow: the same run carries on
        head.rejoin()
        assert until(head, lambda: head.welcomed >= 2, 5)
        asks = head.asks
        assert until(head, lambda: head.asks > asks + 20, 5)
        assert len(sup.handset.rejoins) == 2
        # the headset goes silent past AWAY: Beni sits (PRACTICE prints it), the run waits
        head.quiet = True
        time.sleep(5.5)
        head.quiet = False
        assert until(head, lambda: any(s[0] == "sitting" for s in head.states), 5), head.states
        assert sup.sat and sup.ended is None
        head.request("stand")
        assert until(head, lambda: head.states[-1][0] == "running", 15), head.states
        head.stop()
        thread.join(10)
        assert sup.ended == "Stopped by headset"
        assert any(s[0] == "ended" for s in head.states) or not thread.is_alive()
    finally:
        head.stop()
        head.close()
        thread.join(5)
    saved = sorted(p.name for p in tmp_path.glob("Beni-practice-*-s*.json"))
    assert len(saved) >= 3


def test_beni_is_found_on_its_hotspot_then_the_last_lan_address_then_by_a_sweep(tmp_path):
    from benibridge import pilot
    path = tmp_path / "beni-address.txt"
    on_hotspot = lambda a, p: "192.168.7.23"                       # noqa: E731
    at_home = lambda a, p: "192.168.1.50"                          # noqa: E731
    swept = []

    def find():
        swept.append(1)
        return ["192.168.1.77"]
    assert pilot.beni_address(route=on_hotspot, find=find, path=path) == "192.168.7.1"
    assert pilot.beni_address(route=at_home, find=find, path=path) == "192.168.1.77"
    assert pilot.remembered(path) == "192.168.1.77" and len(swept) == 1
    assert pilot.beni_address(route=at_home, find=find, path=path) == "192.168.1.77"
    assert len(swept) == 1                                         # the last address, no sweep
    assert pilot.beni_address(3, route=at_home, find=lambda: [], path=path) == "192.168.1.77"
    with pytest.raises(ValueError):
        pilot.beni_address(route=at_home, find=lambda: [], path=tmp_path / "none.txt")


def test_a_quiet_headset_never_ends_a_supervised_segment(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, away=600.)
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        sup = box["sup"]
        segments = len(sup.segments)
        head.quiet = True
        time.sleep(4.)                                   # past the old 2 s "Headset silent"
        head.quiet = False
        assert until(head, lambda: head.asks > 0 and head.states[-1][0] == "running", 5)
        assert len(sup.segments) == segments and sup.refusals == []
        assert all(s[0] != "fault" for s in head.states), head.states
    finally:
        head.stop()
        head.close()
        thread.join(10)


def test_voice_on_practice_listens_talks_and_survives_a_rejoin(tmp_path, runtime):  # noqa: F811
    from benibridge import fpv_voice as fv
    view, box, head, thread = start(tmp_path)
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        head.voice(True)
        assert until(head, lambda: len(head.heard) > 20, 5), head.voice_lines[-3:]
        assert head.voice_lines[-1][:2] == ["on", "off"]
        head.voice(True, "open", 1)
        import math
        import struct
        from nebi.intercom import OpusEncoder
        enc = OpusEncoder()
        tone = struct.pack("<960h", *[int(6000*math.sin(2*math.pi*300*i/48000)) for i in range(960)])
        frames = [f for _ in range(10) for f in enc.encode(tone)]
        for opus in frames:
            head.talk(opus)
            head.pump(.02)
        assert until(head, lambda: frames[-1] in head.heard, 3)    # the stand-in's echo
        sup = box["sup"]
        assert sup.voice.counts["played"] >= 5
        voice = sup.voice.report()
        assert voice["counts"]["talk_in_open"] == 10 and voice["talk"]["frames"] == 10
        assert voice["practice_talk"]["talk_frames_decoded"] >= 5
        assert voice["practice_talk"]["talk_frames_with_sound"] >= 5
        assert any("mic open" in e[1] for e in voice["events"])
        # a rejoin: new key, the app says its wish again; listening resumes
        head.rejoin()
        assert until(head, lambda: head.welcomed >= 2, 5)
        n = len(head.heard)
        head.voice(True)
        assert until(head, lambda: len(head.heard) > n + 10, 5)
        assert sup.ended is None and all(s[0] != "fault" for s in head.states)
    finally:
        head.stop()
        head.close()
        thread.join(10)


def test_a_reopened_app_that_has_not_begun_holds_beni_s_session(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path)
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        sup = box["sup"]
        segments = len(sup.segments)
        # the app is reopened: a new hello, and its answers are "wait" ones until Begin
        head.rejoin()
        assert until(head, lambda: head.welcomed >= 2, 5)
        real_send = head.send

        def waiting(text):
            if " pose " in text:
                parts = text.split(" ")
                text = " ".join(parts[:5] + ["lwait"])
            real_send(text)
        head.send = waiting
        head.pump(3.)
        head.send = real_send
        assert until(head, lambda: head.asks > 0 and head.states[-1][0] == "running", 5)
        assert len(sup.segments) == segments, sup.segments
    finally:
        head.stop()
        head.close()
        thread.join(10)


def test_the_headset_joins_over_ipv6_too(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, host="::1")
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        assert head.pictures > 0
    finally:
        head.stop()
        head.close()
        thread.join(10)


def test_an_ipv4_headset_through_the_dual_socket_is_still_private():
    assert fs.private_peer("::ffff:192.168.1.5", "192.168.1.123")
    assert not fs.private_peer("::ffff:192.168.1.123", "192.168.1.123")   # the Mac itself
    assert not fs.private_peer("::ffff:8.8.8.8", "192.168.1.123")
    assert fs.private_peer("fe80::1%en0", "192.168.1.123")


def test_the_headset_socket_takes_both_ip_versions():
    import socket
    sock = fs.head_socket(0)
    try:
        assert sock.family in (socket.AF_INET6, socket.AF_INET)
        if sock.family == socket.AF_INET6:
            assert sock.getsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY) == 0
    finally:
        sock.close()


def test_the_picture_rate_ignores_reports_before_pictures_show_and_climbs_back():
    from benibridge import standing_fpv as sf
    rate = sf.PictureRate()
    # a weak spell: a third of the pictures never arrive, twice -> 60 to 30 to 20
    t, sent, got = 0., 0, 0
    for _ in range(3):
        t += 1.1
        sent += 30
        got += 20
        rate.report(t, sent, got)
    assert rate.rate == 20
    # clean again: back to 30, then 60, a few seconds each
    for _ in range(12):
        t += 1.1
        sent += 20
        got += 20
        rate.report(t, sent, got)
    assert rate.rate == 60, rate.log


def test_the_runner_counts_arrived_pictures_and_skips_reports_before_the_view_shows():
    from types import SimpleNamespace
    from benibridge import standing_fpv as sf
    runner = sf.FpvRunner.__new__(sf.FpvRunner)
    runner.rate, runner.seen_feedback = sf.PictureRate(), 0
    runner.sender = SimpleNamespace(counts={"pictures": 0})
    seen = []
    runner.rate.report = lambda t, sent, arrived: seen.append((t, sent, arrived))
    runner.feedback = [[1., 0, 0, 0, 5, 20, "found"],        # view not open: skipped
                       [2., 10, 12, 30, 60, 22, "found"],    # received 30, shown 10
                       [3., 20, 25]]                         # an older app: shown only
    runner.video = SimpleNamespace(newest=lambda: None)
    orig = sf.look.LookRunner._pictures
    sf.look.LookRunner._pictures = lambda self, now: None
    try:
        runner._pictures(3.5)
    finally:
        sf.look.LookRunner._pictures = orig
    assert [a for _, _, a in seen] == [30, 20]


def test_the_drive_verdict_says_when_a_push_was_too_small():
    from benibridge import standing_headdrive as hd
    log = [(t/50, (210, 0), None) for t in range(200)]
    rows = [[t/10, "follow", 0, 3, 0] for t in range(40)]
    out = hd.drive_response(log, rows, 25, starts={"forward": 200, "backward": 40})
    assert out["forward"]["verdict"] == "push too small to judge"
    log = [(t/50, (400, 0), None) for t in range(200)]
    out = hd.drive_response(log, rows, 25, starts={"forward": 200, "backward": 40})
    assert out["forward"]["verdict"] == "did not move"


def test_the_checklist_marks_only_what_passed_a_meaningful_level():
    log = []
    t = 0.
    for ch0, ch1, cmd in ([(320, 0, ("mm", 200, 200))]*60 + [(250, 0, ("mm", 100, 100))]*60
                          + [(0, 160, ("mm", 120, -120))]*60 + [(0, -100, ("mm", -80, 80))]*60):
        log.append((t, (ch0, ch1), cmd))
        t += .02
    report = dict(result="Stopped by headset", events_ms=[[0, "headset began"], [3000, "following"]],
                  supervisor=dict(rejoins=[[0, "::ffff:192.168.1.5:5000"]],
                                  voice=dict(counts=dict(heard=40, talk_in=30),
                                             practice_talk=dict(talk_frames_decoded=30,
                                                                talk_frames_with_sound=12))),
                  view=dict(headset=dict(pictures_shown=500)))
    check = fs.checklist(report, log)
    assert check["seen"] == dict(joined=True, picture=True, look=True, forward=True, backward=False,
                                 turn_left=False, turn_right=True, listen=True, talk=True, stop=True)
    assert "backward not seen" in fs.checklist_line(check)
    assert check["talk_with_sound"] == 12


def test_a_tilt_and_a_late_packet_pause_then_carry_on_with_no_begin(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, "FPV PRACTICE LATE=4 TILT=8 WALLS=OFF")
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        sup = box["sup"]
        assert head.opts.get("walls") == "0"                          # the switch reaches the app
        head.push = (300, 300)                                        # both hands push through it all
        assert until(head, lambda: any(s[2].startswith("Pitch beyond") for s in sup.segments), 15), \
            sup.segments
        # the fault pauses; the headset, still begun, brings it back with no Begin
        assert until(head, lambda: head.states[-1][0] == "running", 15), head.states
        assert any("Resuming" in s[1] for s in head.states), head.states
        assert sup.ended is None and sup.carry
        asks = head.asks                                              # the look is back (no
        assert until(head, lambda: head.asks > asks + 20, 5)          # recording here: no pictures)
        head.stop()
        thread.join(10)
        assert sup.ended == "Stopped by headset"
    finally:
        head.stop()
        head.close()
        thread.join(5)
    import json
    reports = [json.loads(p.read_text()) for p in sorted(tmp_path.glob("Beni-practice-*-s*.json"))]
    first, last = reports[0], reports[-1]
    assert first["late_robot_packets"] and first["result"].startswith("Pitch beyond")
    assert first["words_sent"] and len(first["words_sent"][0][1]) == 16   # 8-byte words, hex
    assert "loop" in first
    # driving waits for a fresh pinch after the pause: the push held through it never drives
    assert all(w == [0, 0] for _, w, _ in last["drive_ms"]), "a pinch held through a pause drove"


class FakeDecoder:
    """Stands in for the HEVC decoder: every unit fed becomes the newest 'JPEG'."""

    def __init__(self, *a, on_shift=None, **kw):
        self.on_shift = on_shift
        self.newest = None
        self.counts = dict(sent=0, decoded=0, skipped=0, resyncs=0, dropped=0, drop_events=0)
        self.events, self.decoded_at = [], []

    def feed(self, arrived, unit):
        self.counts["sent"] += 1
        self.counts["decoded"] += 1
        self.decoded_at.append(arrived)
        if self.on_shift is not None:
            self.on_shift(arrived, (0., 0., 0., .95))
        self.newest = (arrived, b"\xff\xd8" + bytes(600) + b"\xff\xd9")

    def poll(self):
        pass

    def close(self):
        pass


def recording(tmp_path):
    from benibridge import video_measure as vm
    path = tmp_path / "synthetic.hevcraw"
    with open(path, "wb") as f:
        for i in range(30*4):
            unit = b"\x00\x00\x00\x01" + bytes([i % 250 + 1])*40
            f.write(vm.RAW_HEADER.pack(100 + i/30, len(unit)) + unit)
    return path


def test_a_fresh_hello_at_a_fault_carries_on_and_pictures_come_back(tmp_path, runtime, monkeypatch):  # noqa: F811
    from benibridge import video_measure as vm
    monkeypatch.setattr(vm, "LiveDecoder", FakeDecoder)
    rec = recording(tmp_path)
    monkeypatch.setattr(fp, "newest_recording", lambda *a: rec)
    view, box, head, thread = start(tmp_path, "FPV PRACTICE TILT=6")
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        sup = box["sup"]
        assert until(head, lambda: head.pictures > 20, 5), "no pictures in the first segment"
        assert until(head, lambda: any(s[2].startswith("Pitch beyond") for s in sup.segments), 15)
        # at the fault the app says hello again (the live run's re-hello) and is not answering
        # with poses yet: having begun, it says so, and the Mac carries on past the Begin wait
        head.waiting = True
        head.rejoin(began=True)
        assert until(head, lambda: head.welcomed >= 2, 5)
        assert until(head, lambda: sup.runner is not None and sup.runner.trial.phase != "wait", 10), \
            sup.runner.trial.phase
        head.waiting = False
        assert until(head, lambda: head.states[-1][0] == "running", 15), head.states
        pictures = head.pictures
        assert until(head, lambda: head.pictures > pictures + 20, 6), "pictures did not come back"
        head.stop()
        thread.join(10)
    finally:
        head.stop()
        head.close()
        thread.join(5)
    import json
    reports = [json.loads(p.read_text()) for p in sorted(tmp_path.glob("Beni-practice-*-s*.json"))]
    assert any(e[1].startswith("headset began (carried") for r in reports for e in r["events_ms"])


def test_picture_numbers_keep_rising_across_segments():
    from benibridge import standing_view as view

    class Handset:
        sid, key, peer = "s" * 36, bytes(32), ("127.0.0.1", 9)

    class Sock:
        def sendto(self, data, peer):
            pass
    h = Handset()
    first = view.Sender(h, 213.4)
    for _ in range(5):
        first.send(Sock(), b"j" * 100, 0., 0, 0.)
    second = view.Sender(h, 213.4)                  # a new segment's sender
    second.send(Sock(), b"j" * 100, 0., 0, 0.)
    assert second.number == 6


def test_the_beni_noise_wish_reaches_the_mac_and_the_app_sees_the_level_in_use(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, "FPV PRACTICE NOISE=HIGH")
    try:
        head.hello()
        assert until(head, lambda: head.opts.get("noise") == "high", 10), head.opts
        head.send(f"pan1 {head.sid} noise off")
        assert until(head, lambda: head.opts.get("noise") == "off", 5), head.opts
        head.stop()
        thread.join(10)
    finally:
        head.stop()
        head.close()
        thread.join(5)
    from benibridge import fpv_clean
    assert fpv_clean.remembered() == "off"


def test_the_top_speed_wish_reaches_the_mac_and_is_remembered(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, "FPV PRACTICE SPEED=NORMAL")
    try:
        head.hello()
        assert until(head, lambda: head.opts.get("speed") == "normal", 10), head.opts
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        head.send(f"pan1 {head.sid} speed fast")
        assert until(head, lambda: head.opts.get("speed") == "fast", 5), head.opts
        head.stop()
        thread.join(10)
    finally:
        head.stop()
        head.close()
        thread.join(5)
    from benibridge import fpv_clean
    assert fpv_clean.remembered(key="speed", choices=("normal", "fast"), default="fast") == "fast"


def test_after_a_tilt_fault_the_run_waits_for_beni_to_steady(tmp_path, runtime):  # noqa: F811
    view, box, head, thread = start(tmp_path, "FPV PRACTICE TILT=6")
    try:
        head.hello()
        assert until(head, lambda: head.states and head.states[-1][0] == "running", 15), head.states
        sup = box["sup"]
        assert until(head, lambda: any(s[2].startswith("Pitch beyond") for s in sup.segments), 15)
        assert until(head, lambda: head.states[-1][0] == "running", 15), head.states
        head.stop()
        thread.join(10)
    finally:
        head.stop()
        head.close()
        thread.join(5)
    import json
    reports = [json.loads(p.read_text()) for p in sorted(tmp_path.glob("Beni-practice-*-s*.json"))]
    assert any(e[1] == "Beni steady: resuming" for e in reports[-1]["events_ms"])


def test_the_headset_is_told_when_fast_is_off(tmp_path, runtime, monkeypatch):  # noqa: F811
    from benibridge import fpv_speed
    s = fpv_speed.Samples()
    s.got[(2, 1000)] = [100.] * 20                   # no faster than Standard at full push
    from benibridge import standing_turn
    fpv_speed.save(standing_turn.CAL_STORE, s, cap=1.0)
    view, box, head, thread = start(tmp_path, "FPV PRACTICE")
    try:
        head.hello()
        assert until(head, lambda: head.opts.get("fastoff") == "no_faster", 15), head.opts
        head.stop()
        thread.join(10)
    finally:
        head.stop()
        head.close()
        thread.join(5)
