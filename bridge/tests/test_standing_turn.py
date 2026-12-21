"""TURN with synthetic clocks, a simulated Beni that turns, synthetic pictures and no network."""
import io
import struct

import pytest

pytest.importorskip("nebi")
np = pytest.importorskip("numpy")

from benibridge import standing_nod as nod, standing_turn as st, video_measure as vm
from test_standing_nod import BODY, MANUAL, feed, runtime  # noqa: F401
from test_video_measure import FakeProc, settle


# ---- the allowlist -------------------------------------------------------------------------

@pytest.mark.parametrize("channel", [2, 1])
def test_allowlist_moves_only_the_chosen_channel_at_planned_offsets(runtime, channel):  # noqa: F811
    _, media = runtime
    frames = st.turn_words(media, channel)
    planned = {0} | {a for a in st.SIZES} | {-a for a in st.SIZES}
    other = 3 - channel
    tuples = {k: v for k, v in frames.items() if isinstance(k, tuple)}
    assert len(tuples) == 5 + 2*2*len(st.SIZES)
    standing = nod.words(media, st.NEUTRAL)
    for (k, off), raw in tuples.items():
        hb = media.RcHeartbeat.unpack(raw)
        assert hb.ch0 == 1000 and getattr(hb, f"ch{other}") == 1000
        assert getattr(hb, f"ch{channel}") == 1000 + off and off in planned
        assert hb.ch3 == nod.CENTRE + k and 0 <= k <= st.NEUTRAL
        assert off == 0 or k in (st.NEUTRAL, st.NEUTRAL - 1)
        assert hb.roll == 31 and hb.height == 16 and hb.nav_flag == 1 and hb.max_speed == 0
        assert not any((hb.islock, hb.ispause, hb.min_turn_mode, hb.jump_cmd, hb.flip_cmd,
                        hb.jump_mode, hb.third_person_mode, hb.no_liveview))
        if off == 0:
            assert raw == standing[k]                 # the standing tests' own words
    for k in range(0, st.NEUTRAL + 1):
        assert frames[k] == frames[(k, 0)]


def test_wrong_format_or_channel_blocks_start(runtime, monkeypatch):  # noqa: F811
    _, media = runtime
    with pytest.raises(nod.Stop):
        st.turn_words(media, 0)
    real = media.RcHeartbeat

    def drifting(**fields):
        hb = real(**fields)
        if hb.ch2 != 1000:
            hb.ch0 = 1001                             # a turn word that also drives
        return hb
    monkeypatch.setattr(media, "RcHeartbeat", drifting)
    with pytest.raises(nod.Stop, match="format"):
        st.turn_words(media, 2)


@pytest.mark.parametrize("answer,channel", [("TURN", 2), ("turn", 2), ("TURN 2", 2), ("TURN 1", 1),
                                            (" turn  1 ", 1)])
def test_typed_word_picks_the_channel(answer, channel):
    assert st.parse(answer) == channel


@pytest.mark.parametrize("answer", ["", "TURN 3", "TURNS", "TURN 1 2", "NOD"])
def test_anything_else_cancels(answer):
    with pytest.raises(nod.Stop, match="Cancelled"):
        st.parse(answer)


# ---- a simulated Beni ------------------------------------------------------------------------

def play(channel=2, gain=.02, lag=.2, seconds=70, picture=lambda t, s: True, quality=lambda t, s: .95,
         body=lambda t, k: BODY, spin=lambda t, s: 0., stop_at=None, shape="TURN", beni=None, make=None):
    """10 Hz status, 5 ms loop, pictures every 15 ms that show Beni's yaw `lag` s late.

    Beni turns at gain deg/s per count of the turn offset, plus spin(t, step) deg/s.
    beni(true, offset, dt), if given, returns the new true yaw instead (a head pan, say).
    """
    watch, trial, sent = nod.Watch(), (make() if make else st.Turn(channel, shape=shape)), []
    true, history, shown = 0., [(0., 0.)], 0.
    key, word, next_frame = None, None, 0.
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now, body(now, key), MANUAL)
        if i % 3 == 0:
            if picture(now, trial.step):
                past = [y for t, y in history if t <= now - lag]
                seen = past[-1] if past else 0.
                trial.yaw.add(now, (-(seen - shown)*st.PX_PER_DEG, 0., 0., quality(now, trial.step)))
                shown = seen
            else:
                trial.yaw.add(now, None)
        if stop_at is not None and abs(now - stop_at) < .0025:
            trial.stop(now, "Stopped in Terminal")
        trial.tick(now, watch)
        key = trial.request(now)
        watch.label = (trial.phase, key or 0)
        if key is not None and now >= next_frame - 1e-9:     # 50 Hz words, as StandingLink
            sent.append((now, trial.step, key))
            word = key
            next_frame = now + nod.PERIOD if now - next_frame >= nod.PERIOD else next_frame + nod.PERIOD
        off = word[1] if word else 0
        if beni is None:
            true += (gain*off + spin(now, trial.step))*.005
        else:
            true = beni(true, off, .005)
        history.append((now, true))
        if trial.phase == "done":
            break
    return trial, watch, sent


def test_full_sequence_on_a_gentle_beni_alternates_and_ends_level():
    trial, _, sent = play(gain=.02)          # 160 counts for 0.4 s: 1.3 degrees
    assert trial.complete and trial.reason is None and trial.finished_early is None
    names = [p.name for p in trial.pulses]
    assert names == [f"{s}{a}" for a in st.SIZES for s in "+-"]
    offs = [key[1] for _, _, key in sent]
    assert set(offs) == {0} | {a for a in st.SIZES} | {-a for a in st.SIZES}
    for _, step, (k, off) in sent:
        assert off == 0 or step == f"{'+' if off > 0 else ''}{off}"
        assert off == 0 or k in (st.NEUTRAL, st.NEUTRAL - 1)
    # Each pulse lasts 0.4 s at 50 Hz: about 20 words
    for a in st.SIZES:
        assert 18 <= sum(1 for _, _, key in sent if key[1] == a) <= 22
    assert sent[-1][2] == (0, 0) and abs(trial.yaw.value) < .5


@pytest.mark.parametrize("channel", [2, 1])
def test_every_request_is_in_the_variants_allowlist(runtime, channel):  # noqa: F811
    _, media = runtime
    frames = st.turn_words(media, channel)
    trial, _, sent = play(channel=channel)
    assert trial.channel == channel
    for _, _, key in sent:
        hb = media.RcHeartbeat.unpack(frames[key])
        assert hb.ch0 == 1000 and getattr(hb, f"ch{3-channel}") == 1000


def test_a_pulse_over_12_degrees_finishes_before_the_next_pulse():
    trial, _, sent = play(gain=.8)           # 20 counts for 0.4 s: 6.4 degrees, 40 counts: 12.8
    assert trial.finished_early is not None and "turned" in trial.finished_early
    big = [p for p in trial.pulses if abs(p.peak) >= st.GATE_TURN]
    assert big and trial.pulses[-1] is big[0]          # nothing sent after it
    last = big[0]
    assert all(key[1] == 0 for t, _, key in sent if t > last.centred)


def test_no_turn_at_all_still_runs_every_size():
    trial, _, _ = play(gain=0.)
    assert trial.complete and len(trial.pulses) == 2*len(st.SIZES)


def test_a_turn_still_going_at_the_gate_finishes():
    # After the first pulse Beni keeps creeping at 4 deg/s: under the 5 deg/s stop, over the gate.
    trial, _, _ = play(gain=.02, spin=lambda t, s: 4. if s == "rest +20" else 0.)
    assert trial.finished_early and "did not stop" in trial.finished_early


def test_net_turn_over_25_degrees_finishes():
    # A slow 2.5 deg/s creep from the base on: never fast enough for the rate stops.
    trial, _, _ = play(gain=0., spin=lambda t, s: 2.5 if s not in ("check", "camera on") else 0.,
                       seconds=40)
    why = trial.finished_early or ""
    assert "net turn" in why or "from the start heading" in why or "did not stop" in why


@pytest.mark.parametrize("spin,reason", [
    (lambda t, s: 40. if s == "+20" else 0., "One pulse turned beyond"),
    (lambda t, s: 8. if s == "rest +20" else 0., "Still turning"),
])
def test_extra_stops_centre_at_once(spin, reason):
    trial, _, sent = play(gain=0., spin=spin, seconds=60)
    assert trial.reason and trial.reason.startswith(reason), trial.reason
    stop_ms = next(ms for ms, text in trial.events if text.startswith("stopped"))
    after = [key for t, _, key in sent if (t - trial.began)*1000 > stop_ms]
    assert after and all(key[1] == 0 for key in after)
    ks = [key[0] for key in after]
    assert ks[-1] == 0 and all(b - a in (0, -1) for a, b in zip(ks, ks[1:]))


def test_net_turn_beyond_30_stops():
    # A big drift while a later pulse is still within its own 15 degree limit.
    # A steady 4.5 deg/s creep: under the 5 deg/s stop, so only the net turn can end it.
    trial, _, sent = play(gain=0., spin=lambda t, s: 4.5 if s not in ("check", "camera on", "settle", "done")
                          else 0., seconds=40)
    assert trial.reason == "Net turn beyond 30 degrees"
    stop_ms = next(ms for ms, text in trial.events if text.startswith("stopped"))
    assert all(key[1] == 0 for t, _, key in sent if (t - trial.began)*1000 > stop_ms)


def test_picture_lost_during_a_pulse_centres_and_stops():
    start = []

    def picture(t, s):
        return not start or not (start[0] + .05 < t < start[0] + 1.)
    trial = None

    class Watching(st.Turn):
        def _entered(self, now, watch):
            super()._entered(now, watch)
            if self.phase == "+40" and not start:
                start.append(now)
    original = st.Turn
    st.Turn = Watching
    try:
        trial, _, sent = play(picture=picture)
    finally:
        st.Turn = original
    assert trial.reason == "Picture measurement lost while turning"
    stop_ms = next(ms for ms, text in trial.events if text.startswith("stopped"))
    assert all(key[1] == 0 for t, _, key in sent if (t - trial.began)*1000 > stop_ms)


def test_poor_picture_between_pulses_stops_escalation():
    trial, _, _ = play(quality=lambda t, s: .1 if s == "rest -20" else .95)
    # A whole rest of poor matches: blind at the gate, so the next pulse is never sent.
    assert trial.finished_early and ("interrupted" in trial.finished_early
                                     or "unavailable" in trial.finished_early)


def test_no_usable_picture_never_sends_a_turn():
    trial, _, sent = play(picture=lambda t, s: False, seconds=25)
    assert trial.reason == "No usable camera picture"
    assert all(key[1] == 0 for _, _, key in sent)


def test_moving_instead_of_turning_stops():
    def body(t, key):
        b = dict(BODY)
        if key and key[1]:
            b["trip_odom_dis"] = BODY["trip_odom_dis"] + .2      # rolling, not turning
        return b
    trial, _, _ = play(gain=0., body=body)
    assert trial.reason == "Beni moved instead of turning" and trial.pulses[0].forward


def test_operator_stop_centres_and_ends_gently():
    trial, _, sent = play(gain=.02, stop_at=21.1)
    assert trial.reason == "Stopped in Terminal"
    after = [key for t, _, key in sent if t > 21.1]
    assert after and all(key[1] == 0 for key in after) and after[-1] == (0, 0)


def test_robot_side_stops_still_apply():
    def body(t, key):
        return dict(BODY, roll_angle=200) if t > 22 else BODY
    trial, _, sent = play(body=body)
    assert trial.reason == "Roll changed"
    assert all(key[1] == 0 for t, _, key in sent if t > 22.2)


# ---- report maths ----------------------------------------------------------------------------

class Link:
    def __init__(self, sent):
        self.log = [(t, key) for t, _, key in sent]


def test_pulse_table_measures_turn_rate_delay_and_symmetry():
    trial, watch, sent = play(gain=.05, lag=.2)
    table = st.pulse_table(trial, watch, Link(sent))
    row = next(r for r in table if r["offset"] == 160)
    # 160 counts x 0.05 deg/s per count for 0.4 s = 3.2 degrees at 8 deg/s
    assert row["turn_deg"] == pytest.approx(3.2, abs=.25)
    assert row["peak_rate_deg_s"] == pytest.approx(8., abs=1.)
    assert 150 <= row["delay_ms"] <= 350 and row["words_sent"] >= 18
    assert row["channel"] == "ch2" and not row["forward_flag"]
    minus = next(r for r in table if r["offset"] == -160)
    assert minus["turn_deg"] == pytest.approx(-3.2, abs=.25)
    s = st.summary(trial, table)
    assert s["smallest_offset_that_turned"] == 40 and s["positive_offset_turns"] == "right"
    assert s["rate_fit"]["deg_s_per_count"] == pytest.approx(.05, abs=.01)
    assert s["symmetry"]["160"]["ratio"] == pytest.approx(1., abs=.1)
    assert abs(s["net_yaw_end_deg"]) < .5 and s["channel"] == "ch2"


# ---- live picture yaw --------------------------------------------------------------------------

def scene(seed=3):
    rng = np.random.default_rng(seed)
    base = rng.random((60, 90)).astype(np.float32)
    return np.kron(base, np.ones((8, 8), np.float32))*220      # 480 x 720


def view(big, x, y=0, zoom=1.):
    h, w = vm.HEIGHT, vm.WIDTH
    if zoom != 1.:
        import av
        ch, cw = int(round(h/zoom)), int(round(w/zoom))
        y0, x0 = 96 + y + (h-ch)//2, 168 + x + (w-cw)//2
        crop = big[y0:y0+ch, x0:x0+cw].astype(np.uint8)
        frame = av.VideoFrame.from_ndarray(crop, format="gray").reformat(width=w, height=h)
        return frame.to_ndarray().astype(np.float32)
    return big[96+y:96+y+h, 168+x:168+x+w]


def test_half_shift_measures_turn_tilt_and_expansion():
    big = scene()
    h = vm.HalfShift()
    assert h.measure(view(big, 0)) is None
    dx, dy, ex, q = h.measure(view(big, 7))         # camera turned right: picture moves left
    assert dx == pytest.approx(-7, abs=.3) and abs(dy) < .3 and abs(ex) < .3 and q > .5
    dx, dy, ex, q = h.measure(view(big, 7, 5))
    assert abs(dx) < .3 and dy == pytest.approx(-5, abs=.3)
    pytest.importorskip("av")
    h.reset()
    h.measure(view(big, 0))
    dx, dy, ex, q = h.measure(view(big, 0, zoom=1.04))   # moving towards the scene
    assert ex > 1.5 and abs(dx) < .5


def test_yaw_adds_picture_shifts_into_degrees():
    big = scene()
    h, yaw = vm.HalfShift(), st.Yaw()
    t = 0.
    for x in list(range(0, 38, 2)) + list(range(38, 18, -4)):
        record = h.measure(view(big, x))
        yaw.add(t, record)
        t += 1/60
    # The picture moved 22 px left in all: Beni turned right 22/3.724 degrees.
    assert yaw.value == pytest.approx(22/st.PX_PER_DEG, abs=.2)
    assert yaw.breaks == [] and yaw.skipped == 1 and not yaw.blind(t) and yaw.rate() is not None
    yaw.add(t, (1., 0., 0., .05))                   # one poor match is skipped and the angle held
    assert not yaw.blind(t) and yaw.low == 1 and yaw.skipped == 2
    assert yaw.value == pytest.approx(22/st.PX_PER_DEG, abs=.2)
    assert yaw.blind(t + st.BLIND + .01)            # longer than BLIND without a good match: blind
    yaw.add(t + .5, (0., 0., 0., .9))               # good matches resume: the gap is a break
    assert yaw.breaks == [t + .5] and not yaw.blind(t + .5)


def hevc_pan(xs, size=(720, 960)):
    import av
    from fractions import Fraction

    enc = av.CodecContext.create("libx265", "w")
    enc.width, enc.height, enc.pix_fmt = size[1], size[0], "yuv420p"
    enc.time_base = Fraction(1, 60)
    enc.options = {"x265-params": "log-level=none:keyint=30:bframes=0", "preset": "ultrafast"}
    rng = np.random.default_rng(1)
    base = rng.random((size[0]//8+4, size[1]//8+40)).astype(np.float32)
    big = np.kron(base, np.ones((8, 8), np.float32))*220
    out = []
    for i, x in enumerate(xs):
        luma = big[16:16+size[0], 150+x:150+x+size[1]].astype(np.uint8)
        frame = av.VideoFrame.from_ndarray(np.stack([luma]*3, -1), format="rgb24").reformat(format="yuv420p")
        frame.pts = i
        out += [bytes(p) for p in enc.encode(frame)]
    out += [bytes(p) for p in enc.encode(None)]
    return out


def test_worker_shift_mode_reports_the_turn_of_a_real_hevc_stream():
    pytest.importorskip("av")
    xs = [0]*10 + [5*i for i in range(1, 21)] + [100]*10     # camera pans right 100 px (full size)
    units = hevc_pan(xs)
    src = io.BytesIO(b"".join(struct.pack(">I", len(u)) + u for u in units))
    dst = io.BytesIO()
    clock = iter(i*.02 for i in range(10000))
    vm._worker(src, dst, shift=True, clock=lambda: next(clock))
    out, total, shifts, refs = dst.getvalue(), 0., 0, 0
    i = 0
    while i < len(out):
        code = out[i]
        if code == vm.SHIFT:
            dx, dy, ex, q = vm.SHIFT_RECORD.unpack(out[i+1:i+17])
            total += dx
            shifts += 1
            i += 17
        else:
            refs += code == vm.REFERENCE
            i += 1
    assert refs == 1 and shifts == len(xs) - 1
    assert total == pytest.approx(-100*vm.WIDTH/960, abs=1.)


def test_live_decoder_passes_shift_records_and_breaks():
    got = []
    now = [0.]
    procs = []

    def spawn():
        procs.append(FakeProc(None))
        return procs[-1]
    decoder = vm.LiveDecoder(spawn=spawn, clock=lambda: now[0], on_shift=lambda t, r: got.append((t, r)))
    assert got == [(0., None)]                      # a fresh worker starts a new chain
    from test_video_measure import IDR, PPS, SPS, VPS, unit
    for i in range(3):
        decoder.feed(.1*(i+1), unit(VPS, SPS, PPS, IDR))
    settle(decoder, procs[0], 3)
    procs[0].answer([vm.REFERENCE])
    procs[0].answer([vm.SHIFT] + list(vm.SHIFT_RECORD.pack(-2., .5, 0., .9)))
    procs[0].answer([vm.SHIFT] + list(vm.SHIFT_RECORD.pack(float("nan"), 0., 0., .9))[:9])
    decoder.poll()
    assert got[1] == (.1, None) and got[2][0] == .2
    assert got[2][1] == pytest.approx((-2., .5, 0., .9))
    procs[0].answer(list(vm.SHIFT_RECORD.pack(float("nan"), 0., 0., .9))[8:])
    decoder.poll()
    assert got[3][0] == pytest.approx(.3) and got[3][1] is None                     # an unusable record breaks the chain
    assert decoder.counts["shifts"] == 1 and decoder.counts["decoded"] == 3
    decoder.close()


# ---- HOLD ------------------------------------------------------------------------------------

def head_pan(per_count=.18, speed=20.):
    """A head that moves toward per_count degrees per count at up to `speed` deg/s, and back at 0."""
    def beni(true, off, dt):
        target = per_count * off
        step = max(-speed*dt, min(speed*dt, target - true))
        return true + step
    return beni


def test_hold_on_a_head_pan_runs_every_size_and_records_the_shape(runtime):  # noqa: F811
    _, media = runtime
    frames = st.turn_words(media, 2, st.HOLD_ALLOWED)
    trial, watch, sent = play(shape="HOLD", beni=head_pan(speed=60.), seconds=140)
    assert trial.complete and trial.finished_early is None and trial.reason is None
    sizes = st.HOLD_SIZES + st.EXTEND_SIZES                # 320 x 0.18 = 58 deg: under 65
    assert [p.name for p in trial.pulses] == [f"{s}{a}" for a in sizes for s in "+-"]
    offs = {key[1] for _, _, key in sent}
    assert set(st.HOLD_SIZES) | {320, -320} <= offs and all(o % 4 == 0 and abs(o) <= 320 for o in offs)
    assert offs - {0} - set(st.HOLD_SIZES) - {-a for a in st.HOLD_SIZES} <= set(st.HOLD_ALLOWED) | {-a for a in st.HOLD_ALLOWED}
    ramp = [key[1] for _, step, key in sent if step == "+320"]
    assert ramp[0] == 4 and all(b - a <= 4 for a, b in zip(ramp, ramp[1:]))   # 4 counts per heartbeat
    for _, step, key in sent:
        assert key in frames
    for a in st.HOLD_SIZES:                           # 2 s held at 50 Hz: about 100 words
        assert 97 <= sum(1 for _, step, key in sent if key[1] == a and step == f"+{a}") <= 103
    biggest = trial.pulses[8]                         # +120: 21.6 degrees, held
    assert biggest.peak == pytest.approx(21.6, abs=.5) and abs(biggest.rate_gate) < .5

    class Link:
        log = [(t, key) for t, _, key in sent]
    table = st.pulse_table(trial, watch, Link)
    row = next(r for r in table if r["pulse"] == "+60")
    held = row["yaw_during_hold_deg"]
    assert held["2.0"] == pytest.approx(10.8, abs=.6)      # settled: a position, not a rate
    assert held["1.5"] == pytest.approx(held["2.0"], abs=.6)
    assert row["return_within_1deg_ms"] is not None and row["return_within_1deg_ms"] < 1200
    assert 97 <= row["words_sent"] <= 103
    assert st.summary(trial, table)["variant"] == "HOLD"


def test_hold_stops_a_rate_beyond_25_degrees_still_growing():
    # A turn rate: 0.1 deg/s per count. +120 held 2 s gives 24 deg; the net climbs past 25 on -/+.
    trial, _, sent = play(shape="HOLD", gain=.2, seconds=80)    # +60 held: 24 deg, still turning
    assert trial.reason is not None or trial.finished_early is not None
    assert max(abs(p.farthest) for p in trial.pulses) < st.SHAPES["HOLD"].stop_net + 3
    assert sent[-1][2] == (0, 0)


def test_hold_stops_at_35_degrees_from_the_start_heading():
    trial, _, _ = play(shape="HOLD", beni=head_pan(per_count=.5, speed=60.), seconds=80)
    why = trial.reason or trial.finished_early or ""
    assert "35" in why or "start heading" in why


def test_hold_gates_on_the_residual_rate_two_seconds_after_centring():
    # The head pans and then keeps creeping at 4 deg/s after centring: under 5, over the gate.
    pan = head_pan()

    def beni(true, off, dt, state={"t": 0.}):
        return pan(true, off, dt)
    trial, _, _ = play(shape="HOLD", beni=beni, spin=lambda t, s: 0., seconds=80)
    assert trial.complete
    trial, _, _ = play(shape="HOLD", gain=0., spin=lambda t, s: 4. if s == "rest +20" else 0., seconds=80)
    assert trial.finished_early and "did not stop within 2.0 s" in trial.finished_early


def test_hold_is_ch2_only():
    with pytest.raises(nod.Stop):
        st.Turn(1, shape="HOLD")


def test_one_poor_match_while_turning_does_not_stop():
    seen = []

    def quality(t, step):                              # the second picture of +80 is poor
        if step == "+80":
            seen.append(t)
            return .1 if len(seen) == 2 else .95
        return .95
    trial, _, _ = play(gain=.02, quality=quality)
    assert trial.complete and trial.reason is None and trial.finished_early is None
    assert trial.yaw.skipped == 1 and trial.yaw.breaks == []


def test_hold_extension_needs_every_base_hold_to_be_a_position():
    # A turn rate: the base holds keep growing, so the extension never starts.
    trial, _, sent = play(shape="HOLD", gain=.01, seconds=120)
    assert not any(p.name in trial.extension for p in trial.pulses)
    assert trial.extension_end is not None or trial.finished_early is not None
    assert max(abs(key[1]) for _, _, key in sent) <= 120


def test_hold_extension_skips_sizes_predicted_beyond_65_degrees():
    trial, _, sent = play(shape="HOLD", beni=head_pan(per_count=.22, speed=80.), seconds=140)
    # 0.22 deg/count: 160 = 35, 240 = 53 sent; 320 = 70 predicted, never sent.
    names = [p.name for p in trial.pulses]
    assert "+240" in names and "+320" not in names
    assert "predicted" in (trial.extension_end or "")
    assert max(abs(key[1]) for _, _, key in sent) <= 240


def test_hold_extension_ends_at_the_first_hold_off_the_fit():
    def beni(true, off, dt):              # linear to 120, then saturates at 25 deg
        target = max(-25., min(25., .18*off))
        return true + max(-60*dt, min(60*dt, target - true))
    trial, _, _ = play(shape="HOLD", beni=beni, seconds=140)
    assert "+160" in [p.name for p in trial.pulses]
    assert trial.extension_end and ("off the fit" in trial.extension_end
                                    or "not position-like" in trial.extension_end)


def test_hold_calibration_says_position_for_a_head_and_rate_for_wheels(tmp_path):
    trial, watch, sent = play(shape="HOLD", beni=head_pan(speed=60.), seconds=140)

    class Link:
        log = [(t, key) for t, _, key in sent]
    cal = st.calibrate(trial, st.pulse_table(trial, watch, Link), "r.json", clock=lambda: 5.)
    assert cal["behaviour"] == "position" and cal["sign"] == 1 and cal["time"] == 5.
    assert cal["deg_per_count"] == pytest.approx(.18, abs=.01) and cal["largest_verified_offset"] == 320
    assert .1 < cal["t63_s"] < 1.5 and cal["delay_s"] is not None
    st.write_calibration(tmp_path, st.LOOK_CALIBRATION, cal)
    import json
    assert json.loads((tmp_path / st.LOOK_CALIBRATION).read_text())["behaviour"] == "position"
    trial, watch, sent = play(shape="HOLD", gain=.01, seconds=140)
    Link.log = [(t, key) for t, _, key in sent]
    assert st.calibrate(trial, st.pulse_table(trial, watch, Link), "r.json")["behaviour"] == "rate"


def test_one_slow_return_keeps_a_saturating_pan_a_position():
    """20:48 HOLD on the real Beni: every hold steady, two slow returns, the angle saturating."""
    class P:
        def __init__(self, o, a1, a2, back):
            self.o, self.a1, self.a2, self.back = o, a1, a2, back
    holds = [(20, 3.6, 3.68, -.12), (-20, -4.24, -4.2, -.26), (40, 4.68, 4.66, .06),
             (-40, -5.41, -5.39, 1.6), (60, 8.45, 8.39, 1.43), (-60, -7.68, -7.65, .88),
             (80, 7.47, 7.43, 4.23)]

    class T:
        channel, pulses, extension_end, finished_early = 2, [], None, None
        yaw = type("Y", (), {"series": []})()

        def hold_points(self):
            return holds
    cal = st.calibrate(T(), [], "r.json", clock=lambda: 1.)
    assert cal["behaviour"] == "position" and cal["range_deg"] == 8.4 and cal["saturating"]


def test_turn_words_carry_the_gear_asked_for(runtime):  # noqa: F811
    _, media = runtime
    for gear in (0, 1, 2):
        w = st.turn_words(media, 1, (40, 200), gear=gear)
        assert {media.RcHeartbeat.unpack(word).nav_flag for word in w.values()} == {gear}
        assert all(media.RcHeartbeat.unpack(word).max_speed == 0 for word in w.values())


def test_each_gear_keeps_its_own_turn_curve_and_the_look_falls_back_to_standard(tmp_path):
    from benibridge import standing_look as look, standing_turnrate as tr
    cal = dict(time=1., usable=True, curve=[[100, 10.], [200, 20.]], sign=1, verified_cap=200,
               deg_s_per_count=.1, dead_zone_counts=30)
    st.write_calibration(tmp_path, tr.calibration_name(1), cal)
    assert tr.load(tmp_path, gear=2) is None and tr.load(tmp_path)["verified_cap"] == 200
    assert look.wheels_calibration(tmp_path, gear=2)[0].dead_counts == 30      # Standard's
    st.write_calibration(tmp_path, tr.calibration_name(2), dict(cal, dead_zone_counts=50))
    assert tr.calibration_name(2) == "turn-calibration-g2.json"
    assert look.wheels_calibration(tmp_path, gear=2)[0].dead_counts == 50
    assert look.wheels_calibration(tmp_path, gear=1)[0].dead_counts == 30
