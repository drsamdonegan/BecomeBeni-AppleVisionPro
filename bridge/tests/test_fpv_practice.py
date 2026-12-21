"""PRACTICE: the FPV trial, allowlist and link against a stand-in Beni; no robot socket."""
import struct

import pytest

from benibridge import fpv_practice as fp, standing_console as console, standing_nod as nod
from benibridge import video_measure as vm
from test_standing_nod import runtime  # noqa: F401


class Pictures:
    """Video's shape for the link: counts what the recording hands it."""

    def __init__(self):
        self.units, self.arrivals = [], []

    def segment(self, data, more, arrived):
        self.units.append(data)
        self.arrivals.append(arrived)


def practice(tmp_path, runtime, answer="FPV PRACTICE"):  # noqa: F811
    view = fp.PracticeView(tmp_path)
    long, lead, gain = view.parse(answer)
    view.audit(runtime[1])
    trial = view.make_trial(lead, gain)
    view.video = Pictures()
    watch = nod.Watch()
    link = view.link(None, None, watch, runtime)
    return view, trial, watch, link


def drive(trial, link, t0, t1, value=(0, 0), dt=.005):
    t = t0
    while t < t1:
        if round(t/dt) % 3 == 0:                    # about 66 answers a second, as Beni Nod
            trial.pose(t, value, t)
        trial.last_picture = t                      # pictures arriving
        trial.yaw.last_good = t
        link.update(trial, t)
        t += dt
    return t


def test_practice_needs_no_calibration_and_never_opens_a_robot_link(tmp_path, runtime):  # noqa: F811
    view, trial, watch, link = practice(tmp_path, runtime)
    assert view.caps.ch0_max and view.caps.ch1_max and "PRACTICE" in view.caps.why
    assert view.practice and link.authenticated and link.ready
    assert link.receive(b"anything", 0.) is None


def test_the_stand_in_brings_fpv_to_follow_and_answers_both_hands(tmp_path, runtime):  # noqa: F811
    view, trial, watch, link = practice(tmp_path, runtime)
    t = drive(trial, link, 0., 12.)
    assert trial.phase == "follow" and trial.reason is None, (trial.phase, trial.reason)
    assert watch.problem(t) is None
    t = drive(trial, link, t, t + 3., (0, 0, ("mm", 300, 300)))
    assert trial.wheels[0] > 0 and view.standin.speed > 5
    assert link.unknown_words == 0 and sum(link.sent.values()) > 500
    t = drive(trial, link, t, t + 3., (0, 0, ("mm", 300, -300)))
    assert trial.wheels[1] != 0 and abs(view.standin.heading) > 5
    trial.pose(t, "drive0", t)
    link.update(trial, t + .005)
    assert trial.wheels == (0, 0)
    line = view.line(type("R", (), dict(handset=None))(), t + 2)
    assert "ch0" in line and "stand-in" in line


def test_a_lost_stand_in_makes_the_watch_report_late_status(tmp_path, runtime):  # noqa: F811
    view, trial, watch, link = practice(tmp_path, runtime)
    t = drive(trial, link, 0., 12.)
    link.lose_beni(t, 1.)
    t = drive(trial, link, t, t + .6)
    assert "late" in (watch.problem(t) or "")


def test_the_recording_plays_at_its_own_pace_in_a_loop(tmp_path):
    path = tmp_path / "r.hevcraw"
    with open(path, "wb") as f:
        for i in range(30):
            unit = bytes([i])*10
            f.write(vm.RAW_HEADER.pack(100 + i/30, len(unit)) + unit)
    rec = fp.Recording(path)
    assert len(rec.due(5.)) == 1                            # the first at once
    assert len(rec.due(5.5)) == 15                          # half a second later: 15 more
    got = rec.due(6.5)                                      # the rest, then half of the next loop
    assert rec.loops == 1 and 28 <= len(got) <= 30


def test_newest_recording_skips_small_files(tmp_path):
    (tmp_path / "tiny.hevcraw").write_bytes(b"x")
    assert fp.newest_recording(tmp_path) is None
    big = tmp_path / "big.hevcraw"
    big.write_bytes(struct.pack(">I", 1)*30000)
    assert fp.newest_recording(tmp_path) == big


def test_practice_accepts_private_headsets_only():
    assert fp.private("192.168.1.50") and fp.private("10.0.0.9") and fp.private("192.168.7.3")
    assert fp.private("fe80::1") and fp.private("172.20.1.2")
    assert not fp.private("8.8.8.8") and not fp.private("127.0.0.1") and not fp.private("0.0.0.0")
    assert not fp.private("nonsense")


def test_console_takes_practice():
    assert console.choose("practice") == ("practice", "PRACTICE")
    assert console.choose("FPV PRACTICE TRAVEL=20") == ("practice", "FPV PRACTICE TRAVEL=20")
    assert console.choose("FPV") == ("fpv", "FPV")


def test_practice_parse_takes_fpv_options(tmp_path):
    view = fp.PracticeView(tmp_path)
    view.parse("FPV PRACTICE TRAVEL=20")
    assert view.opts["travel_mm"] == 200
    with pytest.raises(fp.fpv.Stop):
        view.parse("FPV PRACTICE NONSENSE")
