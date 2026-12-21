"""SIT and STAND from the Mac against a fake Beni with a latched stand/fold bit. All fakes."""
import os

import pytest

pytest.importorskip("nebi")
pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from benibridge import standing_nod as nod, standing_posture as posture
from benibridge.feedback import MODE, POWER, ROBOT
from test_standing_nod import BODY, MANUAL, POWER_INFO, encode, runtime  # noqa: F401


# ---- words -----------------------------------------------------------------------------------
def test_two_kinds_of_word_only_and_they_differ_in_the_stand_fold_bit(runtime):  # noqa: F811
    _, media = runtime
    frames = posture.posture_words(media)
    assert sorted(frames, key=str) == sorted([0, 1, 2, 3, 4, posture.FOLD], key=str)
    standing = nod.words(media, 4)
    assert all(frames[k] == standing[k] for k in range(5))       # the standing tests' own words
    fold = media.RcHeartbeat.unpack(frames[posture.FOLD])
    assert fold.islock == 1 and fold.min_turn_mode == 1 and fold.nav_flag == 1 and not fold.ispause
    assert (fold.ch0, fold.ch1, fold.ch2, fold.ch3) == (1000, 1000, 1000, 31)
    diff = int.from_bytes(frames[posture.FOLD], "little") ^ int.from_bytes(frames[0], "little")
    assert diff == 1 << 59 | 1 << 60
    for raw in frames.values():
        assert not int.from_bytes(raw, "little") >> 58 & 1          # bit 58 never set


def test_audit_rejects_any_other_word(runtime, monkeypatch):  # noqa: F811
    _, media = runtime
    monkeypatch.setattr(posture, "folded_words", lambda m: {0: media.RcHeartbeat(
        ch3=31, nav_flag=1, islock=1, min_turn_mode=1, ispause=1).pack()})
    with pytest.raises(posture.Stop):
        posture.posture_words(media)
    monkeypatch.setattr(posture, "folded_words", lambda m: {0: media.RcHeartbeat(
        ch3=31, nav_flag=2, islock=1, min_turn_mode=1).pack()})
    with pytest.raises(posture.Stop):
        posture.posture_words(media)


def test_prompt():
    assert posture.parse(" sit ") == "SIT" and posture.parse("STAND") == "STAND"
    for text in ("", "SIT NOW", "FOLD", "UP"):
        with pytest.raises(posture.Stop):
            posture.parse(text)


# ---- a fake Beni whose bit 59 is latched ----------------------------------------------------------
class Body:
    """Beni's posture from the words it hears: a 0->1 edge folds, a 1->0 edge stands up."""

    def __init__(self, standing, fold_s=2., stand_s=3., fail_stand=None, charging=False):
        self.state, self.locked = (3, 0) if standing else (0, 1)
        self.latch = self.locked              # Beni remembers its last bit 59
        self.fold_s, self.stand_s, self.fail_stand = fold_s, stand_s, fail_stand
        self.change = None
        self.edges = []
        self.flags = 0
        self.charging = charging
        self.roll = -5

    def hear(self, t, raw):
        bit = int.from_bytes(raw, "little") >> 59 & 1
        if bit != self.latch:
            self.edges.append((t, bit))
            self.latch = bit
            self.change = (t, "fold" if bit else "stand")

    def at(self, t):
        if self.change:
            t0, kind = self.change
            if kind == "fold":
                if t - t0 >= self.fold_s:
                    self.state, self.locked = 0, 1
            else:
                self.locked = 0
                if self.fail_stand is not None and t - t0 >= self.fail_stand:
                    self.flags = 0xF0031003 & 0xFFFF
                elif t - t0 >= self.stand_s:
                    self.state = 3
                elif t - t0 >= self.stand_s/2:
                    self.state = 2
                else:
                    self.state = 1
        return (dict(BODY, robot_state=self.state, abnormal_flags=self.flags, roll_angle=self.roll),
                dict(MANUAL, is_locked=self.locked),
                dict(POWER_INFO, power_bits=3 if self.charging else 1))


def drive(runtime, monkeypatch, goal, body, seconds=40., stop_at=None, silent_after=None,  # noqa: F811
          interrupt_at=None, ensure=False, said=None):
    clock = [0.]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    monkeypatch.setattr("time.sleep", lambda _: None)
    transport, media = runtime
    to_app, to_device, heard = [], [], []
    private, dev = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair_id = os.urandom(16)
    watch, trial = nod.Watch(), posture.Posture(goal, ensure, say=(said.append if said is not None else print))
    device = transport.FakeBeni(to_app.append, dev, private.public_key().public_bytes_raw(), pair_id)

    def hb(raw):
        if len(raw) == 8:
            heard.append((clock[0], raw))
            body.hear(clock[0], raw)
    device.ucp.on_hb = hb
    link = posture.PostureLink(to_device.append, (private, pair_id, dev.public_key().public_bytes_raw()),
                               watch, transport, media, trial)

    def exchange():
        for _ in range(35):
            if not to_device and not to_app:
                return
            while to_device:
                device.on_dgram(to_device.pop(0))
            while to_app:
                link.receive(to_app.pop(0), clock[0])
    interrupted = False
    try:
        for i in range(int(seconds*200)):
            now = clock[0] = i*.005
            if i % 20 == 0 and device.chan is not None and (silent_after is None or now < silent_after):
                for topic, fields in zip((ROBOT, MODE, POWER), body.at(now)):
                    device._put(topic, transport.env_sealed(
                        device.chan.seal(encode(topic, fields), topic=transport.aad_suffix(topic))))
            exchange()
            if stop_at is not None and now >= stop_at:
                trial.stop(now, "Stopped in Terminal")
                stop_at = None
            if interrupt_at is not None and now >= interrupt_at:
                raise KeyboardInterrupt
            link.update(trial, now)
            exchange()
            if trial.phase == "done":
                break
    except KeyboardInterrupt:
        interrupted = True
    link.close()
    exchange()
    keys = {raw: k for k, raw in link.frames.items()}
    return [(round(t, 3), keys[raw]) for t, raw in heard], trial, link, interrupted


def first_edge_free(beats, start_latch):
    """The first word Beni hears carries its own latch: no accidental edge."""
    first = beats[0][1]
    return (first == posture.FOLD) == bool(start_latch)


def test_sit_folds_a_standing_beni_and_lets_go_folded(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=True)
    beats, trial, link, _ = drive(runtime, monkeypatch, "SIT", body)
    assert trial.complete and not trial.aborted and trial.reason is None
    assert first_edge_free(beats, 0) and body.edges == [(body.edges[0][0], 1)]   # exactly one edge
    assert (body.state, body.locked) == (0, 1)
    assert beats[-1][1] == posture.FOLD and {k for _, k in beats} == {0, posture.FOLD}
    baseline = [t for t, k in beats if k == 0]
    assert .45 <= baseline[-1] - baseline[0] <= .55
    assert 2. <= trial.reached <= 2.2


def test_stand_stands_a_folded_beni_records_states_and_lets_go_level(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False)
    beats, trial, link, _ = drive(runtime, monkeypatch, "STAND", body)
    assert trial.complete and not trial.aborted
    assert first_edge_free(beats, 1) and [b for _, b in body.edges] == [0]
    assert (body.state, body.locked) == (3, 0)
    assert {s for _, s, _ in trial.states} >= {0, 1, 2, 3}
    report = {}
    posture.build_report(trial, link.watch, link, report)
    assert report["intermediate_states_seen"] == [1, 2] and not report["folded_again"]
    ks = [k for _, k in beats if k != posture.FOLD]
    assert max(ks) == 4 and ks[-1] == 0 and 3 in ks              # level, keep-alive, back to 0
    assert beats[-1][1] == 0


def test_wrong_starting_state_refuses_and_sends_nothing(runtime, monkeypatch):  # noqa: F811
    for goal, standing in (("SIT", False), ("STAND", True)):
        body = Body(standing=standing)
        beats, trial, link, _ = drive(runtime, monkeypatch, goal, body, seconds=15.)
        assert beats == [] and not body.edges and "not" in trial.reason and not trial.complete


def test_charging_refuses_stand(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False, charging=True)
    beats, trial, _, _ = drive(runtime, monkeypatch, "STAND", body, seconds=15.)
    assert beats == [] and "charging" in trial.reason


def test_fault_while_standing_up_folds_for_5_seconds(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False, fail_stand=1.0)
    beats, trial, link, _ = drive(runtime, monkeypatch, "STAND", body)
    assert trial.aborted and "fault" in trial.reason and body.latch == 1
    report = {}
    posture.build_report(trial, link.watch, link, report)
    assert report["folded_again"]
    folds = [t for t, k in beats if k == posture.FOLD]
    edge = body.edges[0][0]
    assert folds[-1] - min(t for t in folds if t > edge) >= 5.


def test_stand_timeout_folds(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False, stand_s=60.)
    beats, trial, _, _ = drive(runtime, monkeypatch, "STAND", body, seconds=40.)
    assert trial.aborted and "within 20 s" in trial.reason and body.latch == 1


def test_sit_timeout_keeps_folding(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=True, fold_s=60.)
    beats, trial, _, _ = drive(runtime, monkeypatch, "SIT", body, seconds=40.)
    assert trial.aborted and "within 15 s" in trial.reason
    assert [b for _, b in body.edges] == [1] and beats[-1][1] == posture.FOLD


def test_stale_status_while_standing_up_folds(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False)
    beats, trial, _, _ = drive(runtime, monkeypatch, "STAND", body, silent_after=3.)
    assert trial.aborted and "late" in trial.reason and body.latch == 1


def test_return_during_stand_folds_and_never_drops_the_bit_again(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False)
    beats, trial, _, _ = drive(runtime, monkeypatch, "STAND", body, stop_at=3.)
    assert trial.aborted and trial.reason == "Stopped in Terminal"
    assert [b for _, b in body.edges] == [0, 1]                  # stood up, then folded
    after = [k for t, k in beats if t >= 3.01]
    assert after and all(k == posture.FOLD for k in after)


def test_ctrl_c_mid_sit_keeps_folding_on_close(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=True)
    beats, trial, link, interrupted = drive(runtime, monkeypatch, "SIT", body, interrupt_at=2.7)
    assert interrupted and trial.aborted and body.latch == 1
    tail = [k for t, k in beats if t >= 2.7]
    assert len(tail) >= int(posture.SIT_ABORT/posture.PERIOD) and set(tail) == {posture.FOLD}


def test_ctrl_c_during_check_sends_nothing(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=True)
    beats, trial, _, interrupted = drive(runtime, monkeypatch, "SIT", body, interrupt_at=.5)
    assert interrupted and beats == [] and not body.edges


def test_ctrl_c_during_stand_baseline_folds_without_an_edge(runtime, monkeypatch):  # noqa: F811
    body = Body(standing=False)
    beats, trial, _, interrupted = drive(runtime, monkeypatch, "STAND", body, interrupt_at=1.8)
    assert interrupted and beats and all(k == posture.FOLD for _, k in beats) and not body.edges


def test_fpv_stand_sends_nothing_when_beni_already_stands(runtime, monkeypatch):  # noqa: F811
    body, said = Body(standing=True), []
    beats, trial, link, _ = drive(runtime, monkeypatch, "STAND", body, seconds=15., ensure=True, said=said)
    assert beats == [] and not body.edges and trial.complete and trial.already and trial.reason is None
    assert said == []


def test_fpv_stand_counts_down_then_stands_a_folded_beni(runtime, monkeypatch):  # noqa: F811
    body, said = Body(standing=False), []
    beats, trial, link, _ = drive(runtime, monkeypatch, "STAND", body, ensure=True, said=said)
    assert trial.complete and not trial.already and (body.state, body.locked) == (3, 0)
    assert said[0].startswith("  Beni will stand up: keep 1 m clear") and said[1:] == ["  3…", "  2…", "  1…"]
    assert beats[0][0] >= posture.STEADY + posture.COUNTDOWN
