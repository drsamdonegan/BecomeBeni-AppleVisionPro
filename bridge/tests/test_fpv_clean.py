"""Beni noise: the Mac's cleaner is strictly fail-open, switches levels, survives its helper."""
import shutil
import struct
import subprocess
import sys
import time

import pytest

from benibridge import fpv_clean as fc
from test_standing_nod import runtime  # noqa: F401

FAKE = r'''
import os, struct, sys, time
mode = sys.argv[1]
n = 0
inp, out = sys.stdin.buffer, sys.stdout.buffer
while True:
    h = inp.read(3)
    if len(h) < 3:
        break
    level, length = h[0], struct.unpack(">H", h[1:3])[0]
    data = inp.read(length)
    n += 1
    if mode == "slow":
        time.sleep(.2)
    if mode == "crash" and n > 5:
        sys.exit(3)
    body = b"" if mode == "empty" and n % 2 == 0 else bytes([level]) + data
    out.write(struct.pack(">H", len(body)) + body + struct.pack(">fff", -30., -60., .3))
    out.flush()
'''


def fake(tmp_path, mode):
    script = tmp_path / "fake_clean.py"
    script.write_text(FAKE)
    starts = []

    def spawn():
        starts.append(time.monotonic())
        return subprocess.Popen([sys.executable, str(script), mode], stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, bufsize=0)
    return spawn, starts


def running(cleaner, seconds=5.):
    end = time.monotonic() + seconds
    cleaner.start()
    while cleaner.proc is None and time.monotonic() < end:
        time.sleep(.01)
    assert cleaner.proc is not None, cleaner.dead


def pump(cleaner, frames, gap=.02):
    for f in frames:
        cleaner.heard(f, time.monotonic())
        time.sleep(gap)
        cleaner.expire(time.monotonic())
    end = time.monotonic() + .5
    while time.monotonic() < end:
        cleaner.expire(time.monotonic())
        time.sleep(.01)


def test_with_no_helper_every_frame_goes_out_at_once_as_it_came():
    got = []

    def broken():
        raise OSError("missing")
    c = fc.Cleaner(got.append, level="low", spawn=broken)
    c.start()
    for i in range(5):
        c.heard(bytes([8, i]), time.monotonic())
    assert got == [bytes([8, i]) for i in range(5)]
    assert c.counts["raw"] == 5


def test_off_sends_the_original_frames_and_never_starts_the_helper(tmp_path):
    spawn, starts = fake(tmp_path, "echo")
    got = []
    c = fc.Cleaner(got.append, level="off", spawn=spawn)
    c.start()
    pump(c, [b"\x08a", b"\x08b"], gap=0)
    assert got == [b"\x08a", b"\x08b"] and starts == []


def test_frames_are_cleaned_in_order_and_the_level_reaches_the_helper(tmp_path):
    spawn, _ = fake(tmp_path, "echo")
    got = []
    c = fc.Cleaner(got.append, level="low", spawn=spawn)
    running(c)
    pump(c, [bytes([8, i]) for i in range(10)])
    assert got == [bytes([1, 8, i]) for i in range(10)]         # 1: low
    assert c.set_level("high")
    pump(c, [b"\x08z"])
    assert got[-1] == b"\x02\x08z"                                # 2: high
    assert c.set_level("off") and c.proc is None
    pump(c, [b"\x08y"], gap=0)
    assert got[-1] == b"\x08y"
    assert c.counts["fail_open"] == 0
    c.stop()


def test_an_empty_reply_sends_that_frame_as_it_came(tmp_path):
    spawn, _ = fake(tmp_path, "empty")
    got = []
    c = fc.Cleaner(got.append, level="high", spawn=spawn)
    running(c)
    pump(c, [b"\x08" + bytes([i]) * 300 for i in range(4)])
    assert got == [b"\x02\x08" + bytes([0]) * 300, b"\x08" + bytes([1]) * 300,
                   b"\x02\x08" + bytes([2]) * 300, b"\x08" + bytes([3]) * 300]
    assert c.counts["not_cleanable"] == 2
    c.stop()


def test_a_slow_helper_never_delays_a_frame_past_60_ms_and_is_restarted(tmp_path):
    spawn, starts = fake(tmp_path, "slow")
    got, sent_at = [], {}
    c = fc.Cleaner(lambda o: got.append((o, time.monotonic())), level="low", spawn=spawn)
    running(c)
    frames = [bytes([8, i]) for i in range(12)]
    for f in frames:
        sent_at[f] = time.monotonic()
        c.heard(f, sent_at[f])
        for _ in range(4):
            time.sleep(.005)
            c.expire(time.monotonic())
    end = time.monotonic() + .3
    while time.monotonic() < end:
        c.expire(time.monotonic())
        time.sleep(.005)
    raw = [(o, t) for o, t in got if o in sent_at]
    assert len(raw) == 12                                          # every frame went out, original
    assert max(t - sent_at[o] for o, t in raw) < .1
    assert c.counts["fail_open"] >= 8
    end = time.monotonic() + fc.RESTART_GAP + 1                  # one start every 2 s at most
    while c.counts["restarts"] < 1 and time.monotonic() < end:
        c.heard(b"\x08x", time.monotonic())
        time.sleep(.02)
        c.expire(time.monotonic())
    assert c.counts["restarts"] >= 1 and len(starts) >= 2
    c.stop()


def test_a_crashed_helper_fails_open_then_comes_back(tmp_path):
    spawn, starts = fake(tmp_path, "crash")
    got = []
    c = fc.Cleaner(got.append, level="low", spawn=spawn)
    running(c)
    pump(c, [bytes([8, i]) for i in range(5)])
    assert got == [bytes([1, 8, i]) for i in range(5)]
    pump(c, [bytes([8, 50 + i]) for i in range(5)])             # the helper dies on the first
    assert all(bytes([8, 50 + i]) in got for i in range(1, 5))    # every frame still went out
    assert len(starts) == 1
    end = time.monotonic() + fc.RESTART_GAP + 3
    while c.proc is None and time.monotonic() < end:
        c.expire(time.monotonic())
        time.sleep(.02)
    assert len(starts) == 2 and c.proc is not None                # restarted in the background
    pump(c, [b"\x08\x99"])
    assert got[-1] == b"\x01\x08\x99"
    c.stop()


def test_seconds_table_counts_frames_levels_and_fail_open(tmp_path):
    spawn, _ = fake(tmp_path, "echo")
    c = fc.Cleaner(lambda o: None, level="low", spawn=spawn)
    running(c)
    pump(c, [bytes([8, i]) for i in range(60)])
    c.expire(time.monotonic() + 2)
    row = c.seconds[0]
    assert row["frames_in"] > 10 and row["cleaned"] == row["frames_in"]
    assert row["dbfs_before"] == -30. and row["dbfs_after"] == -60. and row["helper_ms"] is not None
    assert "noise low" in c.line() and "-30>-60dB" in c.line()
    assert c.report()["counts"]["cleaned"] == 60
    c.stop()


def test_the_level_is_remembered_between_runs(tmp_path):
    path = tmp_path / "settings.json"
    assert fc.remembered(path) == "low"
    fc.remember("high", path)
    assert fc.remembered(path) == "high"
    path.write_text("{oops")
    assert fc.remembered(path) == "low"


def test_the_capture_keeps_frames_as_they_came_up_to_its_limit(tmp_path):
    cap = fc.Capture(tmp_path / "c.opusraw", limit=3)
    for i in range(5):
        cap.add(bytes([8]) * (i + 1))
    cap.close()
    assert fc.read_capture(tmp_path / "c.opusraw") == [b"\x08", b"\x08" * 2, b"\x08" * 3]
    again = fc.Capture(tmp_path / "c.opusraw")                   # the next run overwrites it
    again.add(b"\x08\x01")
    again.close()
    assert fc.read_capture(tmp_path / "c.opusraw") == [b"\x08\x01"]


class Handset:
    def __init__(self):
        self.peer, self.sid, self.key = ("127.0.0.1", 9), "s" * 36, bytes(32)
        self.voice_notes, self.voice_wants, self.noise_wants, self.voice_in = [], [], [], []

    def sign(self, data):
        return data


def test_the_headset_wish_changes_the_level_and_is_remembered(tmp_path):
    from benibridge import fpv_voice
    sent = []
    h = Handset()
    v = fpv_voice.FpvVoice(h, lambda p, a: sent.append(p), log=lambda *a: None)
    assert v.cleaner.level == "low"
    h.noise_wants.append("high")
    v.update(1.)
    assert v.cleaner.level == "high" and fc.remembered() == "high"
    again = fpv_voice.FpvVoice(Handset(), lambda p, a: None, log=lambda *a: None)
    assert again.cleaner.level == "high"
    forced = fpv_voice.FpvVoice(Handset(), lambda p, a: None, log=lambda *a: None, noise="off")
    assert forced.cleaner.level == "off" and fc.remembered() == "off"
    for x in (v, again, forced):
        x.close()


def test_heard_frames_reach_the_headset_sealed_when_the_helper_is_missing_and_are_captured(tmp_path):
    from benibridge import fpv_voice
    sent = []
    h = Handset()
    v = fpv_voice.FpvVoice(h, lambda p, a: sent.append(p), log=lambda *a: None,
                           capture=tmp_path / fc.CAPTURE_NAME)
    v.state = "on"
    v._to_headset(b"\x08hello")
    v.close()
    sealer = fpv_voice.Sealer(h.key, h.sid)
    assert sealer.open(sent[0], fpv_voice.LISTEN) == b"\x08hello"
    assert fc.read_capture(tmp_path / fc.CAPTURE_NAME) == [b"\x08hello"]


def test_practice_plays_the_capture_in_a_loop_else_a_tone_with_a_fan(tmp_path, runtime):  # noqa: F811
    from benibridge import fpv_voice
    cap = fc.Capture(tmp_path / "c.opusraw")
    for i in range(3):
        cap.add(bytes([8, i]))
    cap.close()
    got = []
    p = fpv_voice.PracticeVoice(capture=tmp_path / "c.opusraw")
    p.on_audio, p.active = got.append, True
    p.pump(0.)
    p.pump(.1)
    assert got[:5] == [b"\x08\x00", b"\x08\x01", b"\x08\x02", b"\x08\x00", b"\x08\x01"]
    plain = fpv_voice.PracticeVoice(capture=tmp_path / "missing")
    pcm = plain._tone(10)
    samples = struct.unpack("<960h", pcm)
    assert max(abs(x) for x in samples) > 1000                   # the fan is in it


@pytest.mark.skipif(sys.platform != "darwin" or shutil.which("swiftc") is None,
                    reason="Apple's voice isolation runs on macOS")
def test_the_real_helper_takes_the_fan_out_of_noisy_speech_and_keeps_the_speech():
    helper = fc.build()
    assert helper is not None
    out = subprocess.run([str(helper), "--check"], capture_output=True, text=True, timeout=120).stdout
    import re
    drop = float(re.search(r"drop ([\d.]+) dB", out)[1])
    kept = float(re.search(r"kept (-?[\d.]+) dB", out)[1])
    render = float(re.search(r"render median ([\d.]+) ms", out)[1])
    assert drop > 15 and kept > -4 and render < 10, out
