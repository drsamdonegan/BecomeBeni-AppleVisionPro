"""BecomeBeni voice: sealing, pacing, Beni's acknowledgements, faults and the whole path on PRACTICE."""
import time

import pytest

from benibridge import fpv_voice as fv
from benibridge.standing_fpv import FpvHeadset

KEY = bytes(range(32))
SID = "12345678-1234-1234-1234-123456789abc"
OPUS = bytes([19 << 3]) + b"\x11" * 40          # CELT 20 ms mono, one frame


def test_frames_are_sealed_per_session_and_never_replayed():
    a, b = fv.Sealer(KEY, SID), fv.Sealer(KEY, SID)
    one, two = a.seal(fv.TALK, OPUS), a.seal(fv.TALK, OPUS + b"x")
    assert OPUS not in one
    assert b.open(two, fv.TALK) == OPUS + b"x"
    assert b.open(one, fv.TALK) is None                       # older than the newest: dropped
    assert b.open(two, fv.TALK) is None                       # a replay
    assert b.open(a.seal(fv.TALK, OPUS), fv.LISTEN) is None   # the other direction
    assert fv.Sealer(bytes(32), SID).open(a.seal(fv.TALK, OPUS), fv.TALK) is None
    assert fv.Sealer(KEY, "other").open(a.seal(fv.TALK, OPUS), fv.TALK) is None
    bad = bytearray(a.seal(fv.TALK, OPUS))
    bad[-1] ^= 1
    assert b.open(bytes(bad), fv.TALK) is None


def test_only_single_20_ms_mono_opus_frames_pass():
    assert fv.opus_ok(OPUS)
    assert fv.opus_ok(bytes([1 << 3]) + b"a")                 # SILK NB 20 ms
    assert not fv.opus_ok(bytes([3 << 3]) + b"a")             # SILK 60 ms
    assert not fv.opus_ok(bytes([19 << 3 | 4]) + b"a")        # stereo
    assert not fv.opus_ok(bytes([19 << 3 | 1]) + b"a")        # two frames
    assert not fv.opus_ok(b"")
    assert not fv.opus_ok(bytes([19 << 3]) + b"a" * 960)


def test_the_headset_wish_is_read_from_signed_voice_packets():
    h = FpvHeadset(KEY)
    h.sid, h.peer = SID, ("10.0.0.2", 5)
    h.read(h.sign(f"pan1 {SID} voice 1 open 3".encode()), h.peer, 1.)
    h.read(h.sign(f"pan1 {SID} voice 2 open 3".encode()), h.peer, 1.)      # not a wish
    h.read(h.sign(f"pan1 {SID} voice 1 open 3".encode()), ("10.0.0.9", 5), 1.)
    h.read(b"bva1" + b"\0" * 40, h.peer, 1.)
    h.read(b"bva1" + b"\0" * 40, ("10.0.0.9", 5), 1.)
    assert h.voice_wants == [(True, "open", 3)]
    assert len(h.voice_in) == 1


class FakeBeni:
    """OwnerVoice's interface, scripted."""

    def __init__(self):
        self.ready = True
        self.on_audio = None
        self.ops = []
        self.answers = {}
        self.played = []
        self.begins = 0
        self.unacked_s = 0.
        self.seq = 0

    def operation(self, enabled):
        self.seq += 1
        self.ops.append((self.seq, enabled))
        return self.seq

    def answer(self, seq):
        got = self.answers.get(seq)
        if isinstance(got, Exception):
            raise got
        return got

    def forget(self, seq):
        pass

    def begin_talk(self):
        self.begins += 1

    def play(self, opus, now):
        self.played.append((now, opus))

    def unacked(self, now):
        return self.unacked_s

    def pump(self, now):
        pass


def voice_with(beni):
    h = FpvHeadset(KEY)
    h.sid, h.peer = SID, ("10.0.0.2", 5)
    out = []
    v = fv.FpvVoice(h, lambda packet, peer: out.append(packet), clock=lambda: 0., log=lambda s: None)
    v.attach(beni)
    return v, h, out


def test_listen_starts_on_beni_s_acknowledgement_and_forwards_its_microphone():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    h.voice_wants.append((True, "off", 0))
    v.update(0.)
    assert v.state == "starting" and beni.ops == [(1, True)]
    v.update(.1)
    assert v.state == "starting"
    beni.answers[1] = True
    v.update(.2)
    assert v.state == "on"
    beni.on_audio(OPUS)
    heard = [p for p in out if p[:4] == b"bva1"]
    assert fv.Sealer(KEY, SID).open(heard[0], fv.LISTEN) == OPUS
    lines = [p for p in out if p[:4] == b"pan1"]
    assert any(b" voice on off 0 " in line for line in lines)


def test_talk_is_paced_at_20_ms_and_stale_frames_are_dropped():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    v.want, v.state = (True, "open", 1), "on"
    app = fv.Sealer(KEY, SID)
    for i in range(3):
        h.voice_in.append((app.seal(fv.TALK, OPUS + bytes([i])), h.peer))
    v.update(1.000)
    assert beni.begins == 1 and len(beni.played) == 1
    v.update(1.005)
    assert len(beni.played) == 1                              # not before 20 ms
    v.update(1.021)
    assert len(beni.played) == 2
    v.update(1.400)                                           # the third is 400 ms old by now
    assert len(beni.played) == 2 and v.counts["dropped_old"] == 1
    h.voice_wants.append((True, "open", 2))                   # a new utterance: seq 0 again
    v.update(1.5)
    assert beni.begins == 2


def test_unacknowledged_talk_pauses_sending_for_a_second():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    v.want, v.state = (True, "held", 1), "on"
    app = fv.Sealer(KEY, SID)
    v.update(0.)
    beni.unacked_s = .5
    h.voice_in.append((app.seal(fv.TALK, OPUS), h.peer))
    v.update(.1)
    assert beni.played == [] and v.counts["ack_pauses"] == 1
    beni.unacked_s = 0.
    h.voice_in.append((app.seal(fv.TALK, OPUS), h.peer))
    v.update(.5)
    assert beni.played == []                                  # still inside the pause
    h.voice_in.append((app.seal(fv.TALK, OPUS), h.peer))
    v.update(1.2)
    assert len(beni.played) == 1


def test_a_voice_fault_turns_voice_off_and_retries_after_two_seconds_without_raising():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    v.want = (True, "off", 0)
    v.update(0.)
    beni.answers[1] = RuntimeError("Beni declined the intercom (3)")
    v.update(.1)
    assert v.state == "error" and v.counts["errors"] == 1
    v.update(1.)
    assert v.state == "error" and len(beni.ops) == 1
    v.update(2.2)
    v.update(2.3)
    assert len(beni.ops) == 2 and v.state == "starting"
    v.update(2.3 + fv.START_TIMEOUT + .1)                    # never acknowledged
    assert v.state == "error"


def test_listen_off_stops_beni_s_microphone_and_beni_lost_turns_voice_off():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    v.want, v.state = (True, "off", 0), "on"
    h.voice_wants.append((False, "off", 0))
    v.update(0.)
    assert beni.ops[-1][1] is False and v.state == "stopping"
    beni.answers[beni.ops[-1][0]] = True
    v.update(.1)
    assert v.state == "off"
    v.want, v.state = (True, "open", 1), "on"
    v.detach("Beni link down")
    assert v.state == "off" and v.mic == "off"
    v.update(1.)                                              # no Beni: stays off, no raise
    assert v.state == "off"


def test_practice_voice_chirps_and_echoes_what_the_headset_said():
    pytest.importorskip("nebi")
    p = fv.PracticeVoice()
    got = []
    p.on_audio = got.append
    p.operation(True)
    p.pump(0.)
    p.pump(.2)
    assert len(got) == 11 and all(fv.opus_ok(x) or len(x) < 3 for x in got)
    p.play(OPUS, .2)
    p.pump(.2 + 18 * fv.FRAME + .001)
    assert OPUS in got


def test_owner_voice_uses_fpv_s_own_session_for_the_two_audio_operations_only():
    pytest.importorskip("nebi")
    from types import SimpleNamespace

    class AppCore:
        def __init__(self):
            self.state, self.requests, self.plain = "ready", [], []
            self.ucp = SimpleNamespace(connected=True, on_media=None, snd_nxt=7, unacked={7: 1})
            self.pending, self.responses, self.responses_raw = {}, {}, {}

        def request(self, path, data, topic=None):
            self.requests.append((path, data))
            return 41

        def put_plain(self, topic, raw):
            self.plain.append(topic)

    class Session(AppCore):                       # FPV's session: general requests refused
        def request(self, *a, **k):
            raise RuntimeError("Requests disabled")

        def put_plain(self, *a, **k):
            raise RuntimeError("Publications disabled")

    video = []
    core = Session()
    core.ucp.on_media = lambda stream, data, flags=None: video.append(stream)
    media = SimpleNamespace(SUB_AUDIO=2, F_MORE=1, audio_op_data=lambda op: bytes([op]))
    beni = fv.OwnerVoice(SimpleNamespace(core=core), media)
    assert beni.operation(True) == 41 and core.requests == [("/cmd/audio/op", b"\0")]
    assert beni.answer(41) is None
    got = []
    beni.on_audio = got.append
    core.ucp.on_media(1, b"video", 0)
    core.ucp.on_media(2, OPUS[:10], 1)
    core.ucp.on_media(2, OPUS[10:], 0)
    assert video == [1, 2, 2] and got == [OPUS]           # the picture path still gets its streams
    beni.play(OPUS, 1.)
    assert core.plain == ["app/data/audio/playback_data"]
    assert beni.unacked(1.5) == .5
    core.ucp.unacked = {}
    assert beni.unacked(1.6) == 0.


def test_mic_changes_are_logged_and_talk_is_counted_per_mode_with_bursts():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    v.state = "on"
    h.voice_wants.append((True, "open", 1))
    v.update(1.)
    app = fv.Sealer(KEY, SID)
    for i in range(10):
        h.voice_in.append((app.seal(fv.TALK, OPUS + bytes([i])), h.peer))
        v.update(1. + i*fv.FRAME)
    h.voice_wants.append((True, "off", 1))
    v.update(2.)
    for i in range(5):
        h.voice_in.append((app.seal(fv.TALK, OPUS + bytes([20 + i])), h.peer))
        v.update(3. + i*fv.FRAME)
    r = v.report()
    assert r["counts"]["talk_in_open"] == 10 and r["counts"]["talk_in_off"] == 5
    assert [e[1] for e in r["events"] if "wants" in e[1]] == [
        "headset wants listen on, mic open (talk 1)", "headset wants listen on, mic off (talk 1)"]
    assert r["talk"]["frames"] == 15 and len(r["talk"]["bursts"]) == 2
    assert v.console_line().startswith("voice on listen on mic off talk 15")


def test_practice_decodes_the_headset_talk_and_measures_its_level():
    pytest.importorskip("nebi")
    import math
    import struct
    from nebi.intercom import OpusEncoder
    enc = OpusEncoder()
    tone = struct.pack("<960h", *[int(8000*math.sin(2*math.pi*440*i/48000)) for i in range(960)])
    quiet = bytes(1920)
    p = fv.PracticeVoice()
    for pcm in (tone, tone, quiet):
        for frame in enc.encode(pcm):
            p.play(frame, 0.)
    st = p.stats()
    assert st["talk_frames_decoded"] == 3 and st["talk_undecodable"] == 0
    assert st["talk_frames_with_sound"] >= 1 and st["talk_level_dbfs"]["max"] > -30


def test_the_app_s_voice_notes_reach_the_report_and_never_the_wish():
    beni = FakeBeni()
    v, h, out = voice_with(beni)
    sign = h.sign
    h.read(sign(f"pan1 {SID} vnote mic open chosen".encode()), h.peer, 1.)
    h.read(sign(f"pan1 {SID} vnote Audio route changed. Check your headphones".encode()), h.peer, 1.2)
    h.read(sign(f"pan1 {SID} vnote spoofed".encode()), ("10.9.9.9", 1), 1.3)    # another address
    h.read(sign(f"pan1 {SID} vnote".encode()), h.peer, 1.4)                      # empty: ignored
    v.update(1.5)
    notes = [e[1] for e in v.report()["events"] if e[1].startswith("headset:")]
    assert notes == ["headset: mic open chosen", "headset: Audio route changed. Check your headphones"]
    assert v.want == (False, "off", 0)


def test_the_talk_meter_measures_speech_level_and_never_raises():
    import math
    import struct
    from nebi.intercom import OpusEncoder
    from benibridge.fpv_voice import TalkMeter
    enc = OpusEncoder()
    m = TalkMeter()
    for k in range(50):                                  # 1 s at -20 dBFS peak
        pcm = struct.pack("<960h", *(int(3277*math.sin((i + 960*k)*2*math.pi*220/48000))
                                     for i in range(960)))
        for packet in enc.encode(pcm):
            m.add(packet)
    m.add(b"\xff\x00not opus")
    s = m.summary()
    assert s["speech_frames"] >= 40 and s["clipped_frames"] == 0
    assert -26 < s["speech_rms_dbfs"]["median"] < -20 and -23 < s["speech_peak_dbfs"]["max"] < -17
