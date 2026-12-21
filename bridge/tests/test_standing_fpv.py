"""FPV: COMBO head look plus two-hand tank driving from Beni Nod 7 (and Beni Nod 6's pad)."""
import math

import pytest

from benibridge import standing_combo as sc, standing_console as console, standing_fpv as fpv
from benibridge import standing_headdrive as hd, standing_look as look
from benibridge.pan_trial import Stop
from test_standing_combo import wheels_cal
from test_standing_look import Rows
from test_standing_nod import runtime  # noqa: F401

SID, PEER = "12345678-1234-1234-1234-123456789abc", ("10.0.0.2", 5000)


def caps(**kw):
    base = dict(ch0_max=120, ch0_dead=20, forward_sign=1, ch1_max=200, ch1_dead=25,
                cm_s_per_count=.25, turn_ok=True)
    base.update(kw)
    return hd.Caps(**base)


# ---- the headset's answers --------------------------------------------------------------------
def handset():
    h = fpv.FpvHeadset(b"k"*16)
    h.read(h.sign(f"pan1 {SID} hello".encode()), PEER, 0.)
    return h


def answer(h, now, value):
    ask = h.ask("fpvFollow", now).decode("ascii", "replace").split(" ")
    index, token = ask[3], ask[4]
    return h.read(h.sign(f"pan1 {SID} pose {index} {token} {value}".encode()), PEER, now + .01)


def test_look_answers_with_the_hands_the_pad_or_neither():
    h = handset()
    assert answer(h, 1., "l12:-40") == (1., (12, -40))
    assert answer(h, 2., "l12:-40:500:-1000") == (2., (12, -40, ("stick", 500, -1000)))
    assert answer(h, 2.5, "l12:-40:t180:-35") == (2.5, (12, -40, ("mm", 180, -35)))
    assert answer(h, 3., "lhold") == (3., "hold")
    assert h.read(h.sign(f"pan1 {SID} drive0".encode()), PEER, 4.) == (4., "drive0")
    assert h.releases == 1 and h.driving == 2


def test_bad_drive_answers_are_refused():
    h = handset()
    with pytest.raises(Stop):
        answer(h, 1., "l0:0:1001:0")
    with pytest.raises(Stop):
        answer(h, 1.5, "l0:0:t1000:0")
    assert h.read(b"pan1 x drive0" + b"0"*32, PEER, 2.) is None          # not signed
    assert h.read(h.sign(f"pan1 {SID} drive0".encode()), ("10.0.0.9", 1), 2.) is None


# ---- the allowlist ----------------------------------------------------------------------------
def test_fpv_words_carry_the_gear_in_bits_56_57_and_never_bits_54_55(runtime):  # noqa: F811
    _, media = runtime
    cal, table = wheels_cal(), sc.PanTable()
    w = fpv.FpvWords(media, cal.offsets(), table.offsets(), 31, caps())
    hb = media.RcHeartbeat.unpack(w[(4, (-1000, 1000, 60))])
    assert (hb.ch0, hb.ch1, hb.ch2, hb.ch3, hb.nav_flag, hb.max_speed) == (0, 2000, 1060, 35, 1, 0)
    assert w[(4, (0, -400, 20))] == w[(4, (-400, 20))] and w[(3, 0)] == w[3]
    assert all(media.RcHeartbeat.unpack(word).nav_flag == 1 for _, word in w.items())   # Standard
    assert all((int.from_bytes(word, "little") >> 54) & 3 == 0 for _, word in w.items())
    assert w.get((0, (1001, 0, 0))) is None and w.get((0, (0, 1001, 0))) is None
    assert w.get((0, (50, 0, 62))) is None and w.get((32, (50, 0, 0))) is None
    multi = fpv.FpvWords(media, cal.offsets(), table.offsets(), 31, caps(), gears=(0, 1, 2), gear=1)
    gears = {media.RcHeartbeat.unpack(word).nav_flag for _, word in multi.items()}
    assert gears == {0, 1, 2}
    assert all(media.RcHeartbeat.unpack(word).max_speed == 0 for _, word in multi.items())
    standard = multi[(2, (300, 0, 0))]
    multi.set_gear(2)
    assert media.RcHeartbeat.unpack(multi[(2, (300, 0, 0))]).nav_flag == 2 != \
        media.RcHeartbeat.unpack(standard).nav_flag
    with pytest.raises(sc.Stop):
        fpv.FpvWords(media, cal.offsets(), table.offsets(), 31, caps(), gears=(0, 1), gear=2)
    with pytest.raises(sc.Stop):
        w.set_gear(2)


def test_a_gear_change_only_with_the_wheels_at_zero_and_an_allowed_gear(runtime):  # noqa: F811
    _, media = runtime
    cal, table = wheels_cal(), sc.PanTable()
    trial = following()
    trial.gears = (0, 1)
    trial.words = fpv.FpvWords(media, cal.offsets(), table.offsets(), 31, caps(), gears=(0, 1))
    assert trial.want_gear(0, 1.) and trial.gear == 0 and trial.words.gear == 0
    assert trial.tag_flags(1.) >> fpv.GEAR_SHIFT & 3 == 0
    assert not trial.want_gear(2, 1.)                    # Sport locked
    trial.wheels = (300, 0)
    assert not trial.want_gear(1, 1.) and trial.gear == 0
    trial.wheels = (0, 0)
    trial.pose(2., "gear1", 2.)
    assert trial.gear == 1 and trial.gear_refused == 2 and trial.gear_log[-1] == (2., 1)


def test_the_headset_asks_for_a_gear():
    h = handset()
    assert h.read(h.sign(f"pan1 {SID} gear 2".encode()), PEER, 3.) == (3., "gear2")
    assert h.read(h.sign(f"pan1 {SID} gear 3".encode()), PEER, 3.) is None


def test_forward_and_back_start_at_their_own_counts():
    g = fpv.FpvGate(caps(ch0_dead=38))
    assert g.forward_start == 200 and g.back_start == 40
    tiny = fpv.shape(fpv.DEAD_MM + 1)
    assert g.want(("mm", 9, 9))[0] >= 200 and g.want(("mm", -9, -9))[0] <= -40
    assert g.want(("mm", 300, 300))[0] == 1000 and g.want(("mm", -300, -300))[0] == -1000
    assert tiny > 0
    assert fpv.starts_found({"forward_start": 160, "back_start": 50}) == (160, 50)
    assert fpv.starts_found({"forward_start": 5}) == (200, 40)
    assert fpv.starts_found(None) == (200, 40)


def test_the_push_curve_needs_the_whole_travel_for_full_speed():
    assert fpv.shape(5) == 0. and fpv.shape(300) == 1. and fpv.shape(-400) == -1.
    half = fpv.shape(fpv.DEAD_MM + (fpv.TRAVEL_MM - fpv.DEAD_MM)/2)
    assert half == pytest.approx(1/4)
    g = fpv.FpvGate(caps())
    assert g.want(("mm", 250, 250)) == (1000, 0)                 # both hands all the way: full
    ch0, ch1 = g.want(("mm", 250, -250))                         # tracks opposite: turn on the spot
    assert ch0 == 0 and ch1 == 1000
    assert 360 < g.want(("mm", 129, 129))[0] < 440              # half a push: a quarter of the span
    # linear, half the travel: forward from 200 counts, so half way is 200 + 0.5*800 = 600
    assert fpv.FpvGate(caps(), travel_mm=200, curve=1).want(("mm", 104, 104))[0] == pytest.approx(600, abs=10)
    assert fpv.FpvGate(caps(), travel_mm=200, curve=1).want(("mm", -104, -104))[0] == pytest.approx(-520, abs=10)


# ---- driving inside the look ------------------------------------------------------------------
class Watch(Rows):
    allow_ego = True

    def problem(self, now):
        return None


def following(c=None):
    trial = fpv.DriveLook(c or caps(), lead=0., cal=wheels_cal(), pan_table=sc.PanTable())
    trial.phase, trial.started, trial.began, trial.follow_at = "follow", 0., 0., 0.
    trial.yaw.value, trial.yaw.last_good = 0., 0.
    trial.armed = True                # a plain answer came first, as from the app
    return trial


def test_a_pinch_held_through_a_reconnect_never_drives_the_new_follow():
    trial = following()
    trial.armed = False
    out = run(trial, 0., .5, (0, 0, ("mm", 300, 300)))
    assert all(w == (0, 0) for _, w, _ in out)
    run(trial, .5, .56, (0, 0))                                  # let go: a plain answer
    out = run(trial, .56, 1.2, (0, 0, ("mm", 300, 300)))
    assert out[-1][1][0] > 0


def test_a_lost_headset_holds_the_look_where_it_was():
    trial = following()
    run(trial, 0., .6, (60, 0))
    held = trial.k
    assert held != look_neutral()
    out = run(trial, .6, 3., None)                               # no answers for 2.4 s
    assert trial.lost and trial.k == held and trial.reason is None


def look_neutral():
    from benibridge import standing_follow as follow
    return follow.NEUTRAL


def run(trial, t0, t1, value=None, watch=None, pictures=True):
    watch = watch or Watch()
    out, t = [], t0
    while t < t1:
        if pictures:
            trial.yaw.add(t, (0., 0., 0., .95))                      # a fresh picture
        if value is not None:
            trial.pose(t, value, t)
        trial.tick(t, watch)
        trial.request(t)
        out.append((t, trial.wheels, trial.offset))
        t = round(t + .02, 3)
    return out


def test_both_hands_drive_with_the_rise_limit_and_letting_go_stops_at_once():
    trial = following()
    out = run(trial, 0., 1., (0, 0, ("mm", 300, 300)))
    ch0 = [w[0] for t, w, _ in out]
    at = {round(t, 2): w[0] for t, w, _ in out}
    assert ch0[-1] == 1000 and all(b >= a for a, b in zip(ch0, ch0[1:]))
    assert at[0.2] < 1000 and at[0.4] == 1000                       # about 0.3 s to full
    assert out[-1][2][0] == 1000 and len(out[-1][2]) == 3
    trial.pose(1., "drive0", 1.)
    trial.tick(1.02, Watch())
    trial.request(1.02)
    assert trial.wheels == (0, 0)


def test_a_late_or_plain_answer_drives_nothing():
    trial = following()
    run(trial, 0., .6, (0, 0, ("mm", 300, 300)))
    trial.yaw.add(.88, (0., 0., 0., .95))
    trial.request(.6 + fpv.COMMAND_AGE + .05)                        # no newer answer
    assert trial.wheels == (0, 0) and trial.reasons[-1][1] == "command late"
    trial.pose(1., (0, 0), 1.)
    trial.request(1.01)
    assert trial.wheels == (0, 0)


def test_the_hand_owns_the_wheels_and_its_turn_becomes_straight_ahead():
    trial = following()
    run(trial, 0., 1., (0, 300, ("mm", -200, 200)))                  # head 30 deg right, turn left
    assert not trial.turn.wheels.enabled and trial.wheels[1] < 0
    trial.yaw.value -= 25.                                           # the body turned 25 left
    run(trial, 1., 1.5, (0, 300, ("mm", -200, 200)))
    body = trial.yaw.value - trial.turn.model(1.5)
    assert abs(body) < 1.                                            # heading held while driving
    run(trial, 1.5, 3., (0, 300))                                    # let go
    assert trial.turn.wheels.enabled and trial.reason is None


def test_driving_never_trips_the_look_stops():
    trial = following()
    rows = Watch()
    rows.move(1.5)
    run(trial, 0., 1., (0, 0, ("mm", 300, 300)), rows)
    assert trial.reason is None and trial.episode is None


def test_a_frozen_picture_zeroes_the_wheels_and_they_come_back_with_it():
    trial = following()
    run(trial, 0., .5, (0, 0, ("mm", 300, 300)))
    run(trial, .5, 1.2, (0, 0, ("mm", 300, 300)), pictures=False)
    assert trial.wheels == (0, 0) and trial.reasons[-1][1] == "picture frozen"
    run(trial, 1.2, 1.4, (0, 0, ("mm", 300, 300)))
    assert trial.wheels[0] > 0 and trial.reason is None


def test_no_leash_path_or_speed_stop_in_fpv():
    trial = following()
    rows = Watch()
    trial.gate_.travel, trial.gate_.path = 9., 40.
    run(trial, 0., 1., (0, 0, ("mm", 300, 300)), rows)
    assert trial.reason is None and trial.wheels[0] == 1000
    assert rows.travel_stop is False and rows.speed_limit == math.inf and rows.wheel_limit == math.inf


def test_a_turn_doubt_pauses_head_look_and_never_ends_the_run():
    trial = following()
    trial._soft = True
    trial.halt(1., "Still turning +8.2 deg/s 0.9 s after centring", rate_deg_s=8.2)
    trial._soft = False
    assert trial.reason is None and trial.pauses and trial.look_paused(1.5)
    assert trial.tag_flags(1.5) & fpv.FLAG_LOOK_PAUSED and trial.tag_flags(1.5) >> fpv.GEAR_SHIFT & 3 == 1
    trial.request(1.5)
    assert not trial.turn.wheels.enabled                            # head look leaves the body alone
    assert not trial.look_paused(1. + fpv.LOOK_PAUSE + .01)


def test_the_23_04_and_23_05_late_turns_now_pause_instead_of_stopping():
    """Both FPV runs ended on "Still turning" 6-9 s after the last pinch, in a head-look
    reversal. The same reading in FPV is a pause."""
    trial = following()
    trial.turn.wheels.centred_at = 1.
    trial.late_checked, trial.late_suspect = None, (1., .1)
    trial.yaw.rate = lambda: -8.2
    trial.turn.model = lambda t: 0.
    trial.yaw.last_good = 2.
    trial._turn_stops(2., Watch())
    assert trial.reason is None and trial.pauses and trial.pauses[0][1].startswith("Still turning")


def test_ninety_degrees_from_the_start_still_stops():
    trial = following()
    trial.yaw.value = 95.
    trial._turn_stops(1., Watch())
    assert trial.reason and "90" in trial.reason


def test_practice_caps_never_drive():
    trial = following(caps(ch0_max=0, turn_ok=False))
    run(trial, 0., 1., (0, 0, ("mm", 300, 300)))
    assert trial.wheels == (0, 0) and trial.gate_.zeroed.get("practice only")


def test_prompt_names_the_fpv_phases():
    trial = following()
    assert trial.prompt() == "fpvFollow"
    trial.phase, trial.complete = "done", True
    assert trial.prompt() == "fpvDone"


def test_fpv_view_is_combo_and_audits_its_words(tmp_path, runtime):  # noqa: F811
    v = fpv.FpvView(tmp_path)
    v.parse("FPV")
    assert v.mode == "COMBO"
    v.audit(runtime[1])
    assert isinstance(v.frames, fpv.FpvWords) and isinstance(v.make_trial(.1, 1.), fpv.DriveLook)
    assert isinstance(v.make_headset(b"k"*16), fpv.FpvHeadset)


def test_console_takes_fpv_and_its_options():
    assert console.choose("fpv") == ("fpv", "FPV") and console.choose("HEADDRIVE2") == ("fpv", "FPV")
    assert console.choose("fpv gear=soft travel=20") == ("fpv", "FPV GEAR=SOFT TRAVEL=20")


def test_fpv_options():
    o = fpv.options("FPV GEAR=SOFT TRAVEL=20 CURVE=2 RATE=30 DIM=DARK")
    assert (o["gear"], o["travel_mm"], o["curve"], o["rate"], o["dim"]) == (0, 200, 2., 30, "DARK")
    assert fpv.options("FPV")["gear"] == 1 and fpv.options("FPV")["rate"] == 60
    for bad in ("FPV TRAVEL=200", "FPV AVOID", "FPV FAST", "FPV GEAR=3"):
        with pytest.raises(Stop):
            fpv.options(bad)


def test_sport_stays_locked_until_calibrate_ran_in_sport(tmp_path):
    v = fpv.FpvView(tmp_path)
    assert v.gears == (0, 1, 2) and not v.sport_base   # Sport words for Fast; not as the run's gear
    with pytest.raises(Stop):
        v.parse("FPV GEAR=SPORT")
    v.parse("FPV GEAR=SOFT")
    assert v.opts["gear"] == 0 and v.turn_gear == 0
    from benibridge import standing_turn as st, standing_turnrate as tr
    st.write_calibration(tmp_path, fpv.FORWARD_RESULT, dict(sport_ok=True))
    assert not fpv.FpvView(tmp_path).sport_base              # FORWARD 2 alone is not enough
    st.write_calibration(tmp_path, tr.calibration_name(2), dict(time=1., usable=True, curve=[[100, 10]],
                                                              sign=1, verified_cap=300))
    v = fpv.FpvView(tmp_path)
    assert v.sport_base
    v.parse("FPV GEAR=SPORT")
    assert v.opts["gear"] == 2


def test_look_view_still_plain_look(tmp_path):
    assert isinstance(look.LookView(tmp_path).make_headset(b"k"*16), fpv.Headset)


def test_picture_tags_carry_the_fpv_flags():
    sender = look.LookSender(handset(), 213.4)
    sender.extra = fpv.FLAG_LOOK_PAUSED | 2 << fpv.GEAR_SHIFT
    packet = sender.tag(7, 0, 1.)
    assert packet[22] == fpv.FLAG_LOOK_PAUSED | 2 << fpv.GEAR_SHIFT


def test_the_decoder_is_asked_for_sixty_pictures_a_second():
    from benibridge import video_measure as vm
    made = []
    d = vm.LiveDecoder.__new__(vm.LiveDecoder)
    d.log_path, d.jpeg, d.on_shift, d.jpeg_rate = None, True, None, 60

    class Popen:
        def __init__(self, args, **kw):
            made.append(args)
    import subprocess
    real, subprocess.Popen = subprocess.Popen, Popen
    try:
        d._spawn()
    finally:
        subprocess.Popen = real
    assert made and made[0][-1] == "--rate=60"


def test_the_hand_report_is_read_printed_and_kept():
    h = handset()
    line = "hdiag L1:12:1:0:1 R0:-1:0:1:1 E3:2:1,0:0:0,4:3:1 P7 B125 D2 G3"
    assert h.read(h.sign(f"pan1 {SID} {line}".encode()), PEER, 5.) is None
    assert h.read(h.sign(f"pan1 {SID} hdrop L contact 46 12".encode()), PEER, 5.1) is None
    assert h.read(h.sign(f"pan1 {SID} hdiag nonsense".encode()), PEER, 5.2) is None
    d = h.diag
    assert d.reports == 1 and d.drops == [(5.1, "L", "contact", 46, 12)]
    text = d.summary()
    assert "L 12mm C-H" in text and "R untracked -SH" in text and "pose-nil 7" in text
    assert "both 12.5s" in text and "L3/2/1" in text
    rep = d.report(5.)
    assert rep["latest"]["hands"]["R"]["system"] and rep["drops_ms"] == [[100, "L", "contact", 46, 12]]
    assert h.read(h.sign(f"pan1 {SID} {line}".encode()), ("10.0.0.9", 1), 6.) is None   # other peer
    assert d.reports == 1


def test_fpv_prints_the_wheels_and_hands_once_a_second(tmp_path):
    view = fpv.FpvView(tmp_path)
    view.trial = following()
    runner = type("R", (), dict(handset=handset()))()
    assert "hands: no report yet" in view.line(runner, 10.)
    assert view.line(runner, 10.5) is None


def test_a_weak_link_thins_the_pictures_and_a_clean_one_brings_them_back():
    r = fpv.PictureRate(60)
    assert r.rate == 60
    r.report(0., 0, 0)
    r.report(1., 60, 30)                  # half the pictures never shown
    assert r.rate == 30
    r.report(2., 90, 45)
    assert r.rate == 20
    sent = [t for t in [i*.005 for i in range(400)] if r.may_send(t)]
    assert 38 <= len(sent) <= 42           # 20 a second over 2 s
    for t in range(3, 8):
        r.report(float(t), 90 + 20*(t-2), 45 + 20*(t-2))      # every picture shown
    assert r.rate == 30 and r.log[-1][1] == 30              # 3 clean seconds: one step up
    for t in range(8, 12):
        r.report(float(t), 190 + 30*(t-7), 145 + 30*(t-7))
    assert r.rate == 60 and r.log[-1][1] == 60              # and back to the top


def test_the_app_sets_travel_and_curve_within_the_prompt_s_bounds():
    h = handset()
    assert h.read(h.sign(f"pan1 {SID} set travel 20".encode()), PEER, 3.) == (3., "travel20")
    assert h.read(h.sign(f"pan1 {SID} set curve 25".encode()), PEER, 3.) == (3., "curve25")
    assert h.read(h.sign(f"pan1 {SID} set travel 99".encode()), PEER, 3.) is None
    assert h.read(h.sign(f"pan1 {SID} set curve 5".encode()), PEER, 3.) is None
    assert h.read(h.sign(f"pan1 {SID} set speed 9".encode()), PEER, 3.) is None
    assert h.settings == {"travel": "travel20", "curve": "curve25"}
    trial = following()
    trial.pose(3., "travel20", 3.)
    trial.pose(3., "curve25", 3.)
    assert trial.gate_.travel_mm == 200 and trial.gate_.curve == 2.5
    assert trial.gate_.want(("mm", 200, 200))[0] == 1000          # full speed at 20 cm now


def test_the_mix_comes_before_the_curve_so_spins_spin_and_straight_pushes_go_straight():
    y, x = fpv.mix(150, -150)
    assert y == 0 and x > 0                                      # equal and opposite: no throttle
    assert fpv.mix(150, 150)[1] == 0                             # equal: no turn
    assert fpv.mix(200, 185)[1] == 0                             # 7 mm apart in 186: still straight
    assert fpv.mix(200, 140)[1] > 0                              # a real difference turns
    # the run's uneven right spin (L +88, R -153) now turns more than it reverses
    y, x = fpv.mix(88, -153)
    assert abs(x) > 4*abs(y)


def test_the_practice_run_s_pushes_through_the_new_shape():
    """Hand travel recorded on 21 December (build 32 PRACTICE) and what the new shape makes of it."""
    g = fpv.FpvGate(caps())
    cases = {"forward": ((208, 201), (444, 41)), "back": ((-163, -158), (-177, -32)),
             "spin left": ((17, 220), (353, -212)), "spin right": ((79, -156), (-96, 95))}
    out = {k: g.want(("mm",) + push) for k, (push, _) in cases.items()}
    assert out["forward"][1] == 0 and out["back"][1] == 0            # no drift on a straight push
    assert out["forward"][0] > 444 and out["back"][0] < -177         # more speed for the same push
    assert out["spin right"][1] > 2*95 and abs(out["spin right"][0]) < 100
    assert out["spin left"][1] < 0 and out["spin left"][0] > 0


def test_a_typed_beni_address_is_remembered_and_tried_first(monkeypatch, tmp_path):
    from benibridge import pilot
    saved = []
    monkeypatch.setattr(pilot, "remember", lambda a, path=None: saved.append(a))
    assert fpv.options("FPV BENI=192.168.1.50")["beni"] == "192.168.1.50" and saved == ["192.168.1.50"]
    for bad in ("BENI=8.8.8.8", "BENI=127.0.0.1", "BENI=beni.local", "BENI=192.168.1"):
        with pytest.raises(fpv.Stop):
            fpv.options("FPV " + bad)
    assert saved == ["192.168.1.50"]
    assert "beni" not in fpv.options("FPV GEAR=STANDARD")


# ---- pauses that carry on (owner's go, 21 December) ---------------------------------------------
def test_a_robot_packet_read_late_zeroes_the_wheels_briefly_and_never_ends_the_run():
    from benibridge import standing_follow as follow
    trial = following()
    run(trial, 0., .6, (0, 0, ("mm", 300, 300)))
    assert trial.wheels[0] > 0

    class Link:
        def receive(self, data, now):
            pass

    runner = follow.Runner.__new__(follow.Runner)
    runner.trial, runner.link = trial, Link()
    runner.robot(b"x", .6, waited=follow.DELAY_LIMIT + .05)        # the live run's late read
    assert trial.reason is None and trial.late_packets == [(.6, 125.0)]
    trial.yaw.add(.62, (0., 0., 0., .95))
    trial.pose(.62, (0, 0, ("mm", 300, 300)), .62)
    trial.request(.62)
    assert trial.wheels == (0, 0) and trial.reasons[-1][1] == "late robot packet"
    out = run(trial, .7, 1.2, (0, 0, ("mm", 300, 300)))          # the hands still push: on again
    assert out[-1][1][0] > 0 and trial.reason is None


def test_other_tools_still_stop_on_a_late_robot_packet():
    from benibridge import standing_follow as follow

    class Trial:
        reason = None

        def stop(self, now, why):
            self.reason = why

    class Link:
        def receive(self, data, now):
            pass
    runner = follow.Runner.__new__(follow.Runner)
    runner.trial, runner.link = Trial(), Link()
    runner.robot(b"x", 1., waited=follow.DELAY_LIMIT + .01)
    assert runner.trial.reason == "Delayed robot packet"


def test_the_loop_drains_every_queued_robot_packet_and_counts_the_waits():
    import socket
    from benibridge import standing_follow as follow
    from benibridge.receive_timing import ArrivalClock
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.bind(("127.0.0.1", 0))
        rx.setblocking(False)
        arrival = ArrivalClock(rx)
        for i in range(5):
            tx.sendto(bytes([i]), rx.getsockname())
        import time
        time.sleep(.05)
        got = []

        class Runner:
            def robot(self, data, now, waited=0.):
                got.append((data, waited))
        loop = follow.LoopStats(time.monotonic)
        assert follow.drain(rx, arrival, Runner(), loop) == 5
        loop.iteration(5)
        assert [d for d, _ in got] == [bytes([i]) for i in range(5)]
        report = loop.report()
        assert report["robot_reads_per_iteration"] == {"5": 1}
        assert sum(report["robot_packet_wait"].values()) == 5
        assert follow.drain(rx, arrival, Runner(), loop) == 0          # empty: no wait, no error
    finally:
        rx.close()
        tx.close()


def test_the_console_takes_walls_and_noise():
    o = fpv.options("FPV WALLS=OFF NOISE=HIGH")
    assert o["walls"] is False and o["noise"] == "high"
    assert fpv.options("FPV")["walls"] is True and "noise" not in fpv.options("FPV")
    with pytest.raises(Stop):
        fpv.options("FPV WALLS=MAYBE")
