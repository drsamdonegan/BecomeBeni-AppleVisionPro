"""Signed FPV poses through the real watch and practice link, without a socket or robot."""
import hmac

import pytest

from benibridge import standing_fpv as fpv
from benibridge.feedback import MODE, POWER, ROBOT
from test_fpv_practice import drive, practice
from test_standing_fpv import PEER, SID, handset
from test_standing_nod import runtime  # noqa: F401

BASE = bytes(range(32))
MENU = "l0:0 moves"


def join(h, now=0., nonce="a"):
    body = f"pan2 hello {SID} {nonce*32}".encode()
    assert h.welcome(body + hmac.digest(BASE, body, "sha256"), PEER, now)


def answer(h, now, value):
    index, token = h.ask("fpvFollow", now)[:-32].decode().split()[3:5]
    return h.sign(f"pan1 {SID} pose {index} {token} {value}".encode())


def test_only_paired_fresh_single_use_challenges_can_request_actions():
    old = handset()
    assert old.read(answer(old, 1., "l0:0 jump"), PEER, 1.) is None
    h = fpv.FpvHeadset(bytes(32), base=BASE)
    join(h)
    for value in ("l0:0 unknown", "l0:1 jump", "l0:0:t100:100 left", "lhold dance", "l0:0 jump back"):
        assert h.read(answer(h, 1., value), PEER, 1.) is None
    assert h.read(answer(h, 1., "l0:0 jump"), PEER, 1.11) is None
    packet = answer(h, 2., "l0:0 jump")
    assert h.read(packet[:-1] + bytes([packet[-1] ^ 1]), PEER, 2.) is None
    assert h.read(packet, ("10.0.0.3", 5000), 2.) is None
    assert h.read(packet, PEER, 2.) == (2., fpv.ActionPose((0, 0), "jump", h.index))
    assert h.read(packet, PEER, 2.01) is None
    pending = answer(h, 3., "l0:0 right")
    join(h, 3., "b")
    assert h.read(pending, PEER, 3.01) is None


class Cockpit:
    def __init__(self, tmp_path, runtime):
        view, self.trial, self.watch, self.link = practice(tmp_path, runtime)
        self.h = fpv.FpvHeadset(bytes(32), base=BASE)
        join(self.h)
        self.runner = fpv.FpvRunner(self.h, self.trial, self.watch, None, lambda: self.link,
                                    view.video, view.lag, view.focal)
        self.runner.link = self.link
        self.now = drive(self.trial, self.link, 0., 6.)
        self.run(.7)
        assert self.trial.actions.last_status == "ready"

    def run(self, seconds, first=MENU, then=MENU, video=True):
        """5 ms loop, 20 ms pose cadence. Only record actual outgoing heartbeats."""
        words = []
        for i in range(round(seconds * 200)):
            t = self.now
            value = first if i == 0 else then
            if value and i % 4 == 0:
                self.runner.head(answer(self.h, t, value), PEER, t)
            if video:
                self.trial.last_picture = self.trial.yaw.last_good = t
            count = self.link.standin.words
            self.link.update(self.trial, t)
            if self.link.standin.words != count:
                words.append(self.link.standin.word)
            self.now += .005
        return words

    def replies(self):
        return [msg[:-32].decode().split()[4:] for msg, peer in self.h.outbox
                if b" action " in msg[:-32] and peer == PEER and msg == self.h.sign(msg[:-32])]


@pytest.fixture
def cockpit(tmp_path, runtime):  # noqa: F811
    return Cockpit(tmp_path, runtime)


@pytest.mark.parametrize("name,jump,flip", [
    ("jump", 1, 0), ("forward", 0, 1), ("back", 0, 2), ("left", 0, 3), ("right", 0, 4),
])
def test_one_exact_pulse_then_neutral_even_with_another_tap(cockpit, name, jump, flip):
    c = cockpit
    words = c.run(.3, f"l0:0 {name}") + c.run(.2, "l0:0 right")
    assert c.replies() == [[name, "requested"], ["right", "cooldown"]]
    neutral = int.from_bytes(c.link.frames[fpv.NEUTRAL], "little")
    pulse = neutral | jump << 50 | flip << 51
    count = 10 if jump else 9
    assert len(words) == 25
    assert [int.from_bytes(w.pack(), "little") for w in words] == [pulse]*count + [neutral]*(25-count)
    assert c.link.frames.get((fpv.NEUTRAL, (0, 1, 0, name))) is None
    c.trial.follow_end = c.now
    assert fpv.look.look_report(c.runner, c.trial)["turn"]["at_cap_share"] == 0
    assert c.link.frames.get((fpv.NEUTRAL + 1, (0, 0, 0, name))) is None
    assert c.link.frames.get((fpv.NEUTRAL, (0, 0, 0, "unknown"))) is None


@pytest.mark.parametrize("topic,key,bad", [
    (ROBOT, "velocity", 12), (ROBOT, "abnormal_flags", 1), (POWER, "soc", 20),
    (POWER, "power_bits", 3), (MODE, "ego_active", 1),
])
def test_motion_requires_steady_healthy_status_and_never_queues(cockpit, topic, key, bad):
    c = cockpit
    c.watch.feedback.latest[topic][1][key] = bad
    c.link.due = dict.fromkeys(c.link.due, c.now + .08)
    words = c.run(1., "l0:0 jump")
    assert not any(w.jump_cmd or w.flip_cmd for w in words)
    assert ["jump", "requested"] not in c.replies()


@pytest.mark.parametrize("event", ["pause", "sit", "stop", "rejoin", "frozen"])
def test_interrupt_clears_the_rest_of_a_pulse(cockpit, event):
    c = cockpit
    assert c.run(.04, "l0:0 back")[-1].flip_cmd == 2
    if event == "rejoin":
        join(c.h, c.now, "b")
    elif event == "frozen":
        c.trial.last_picture = None
    else:
        c.runner.head(c.h.sign(f"pan1 {SID} {event}".encode()), PEER, c.now)
    words = c.run(.3, video=event != "frozen")
    assert words and not any(w.jump_cmd or w.flip_cmd for w in words)
    assert c.h.motion_until > c.now


def test_horn_is_rate_limited_and_practice_never_uses_the_speaker(cockpit, monkeypatch):
    c = cockpit
    calls = []
    monkeypatch.setattr(fpv, "request_horn", lambda link: calls.append(link) or True)
    c.run(.1, "l12:-8 horn")
    c.run(.1, "l12:-8 horn")
    assert c.replies() == [["horn", "requested"], ["horn", "cooldown"]]
    assert calls == []
    c.trial.actions.practice = False
    c.run(1.)
    c.run(.1, "l0:0 horn")
    assert calls == [c.link]


def test_dance_only_nods_and_pans_then_returns_to_neutral(cockpit):
    c = cockpit
    words = c.run(3., "l0:0 dance")
    assert c.replies() == [["dance", "requested"]]
    assert all(w.ch0 == w.ch1 == 1000 and not (w.jump_cmd or w.flip_cmd or w.jump_mode) for w in words)
    pitch = [w.ch3 - 31 - fpv.NEUTRAL for w in words]
    pan = [c.trial.turn.table.angle(w.ch2 - 1000) for w in words]
    assert -12 <= min(pitch) < 0 < max(pitch) <= 12
    assert -5 <= min(pan) < 0 < max(pan) <= 5
    assert all(w.pack() == c.link.frames[fpv.NEUTRAL] for w in words[-8:])


def test_close_dance_holds_neutral_and_requires_a_new_pinch_after_cooldown(cockpit):
    c = cockpit
    assert any(w.ch2 != 1000 for w in c.run(.5, "l0:0 dance"))
    drive_pose = "l0:0:t250:250"
    assert not c.trial.want_gear(0, c.now)
    words = c.run(2.7, "l0:0", then=drive_pose)
    assert all(w.ch0 == w.ch1 == 1000 for w in words)
    # Aborting a sway returns the head to centre at the calibrated slew.
    pan = [abs(w.ch2 - 1000) for w in words]
    assert all(a >= b for a, b in zip(pan, pan[1:])) and not any(pan[12:])
    assert c.run(.3, "l0:0", then=drive_pose)[-1].ch0 > 1000


def test_late_packet_hold_cancels_motion_and_requires_fresh_settling(cockpit):
    c = cockpit
    assert c.run(.04, "l0:0 jump")[-1].jump_cmd
    c.trial.late_until = c.now + .06
    assert not any(w.jump_cmd for w in c.run(.3))
    c.run(4.)                  # the stand-in's jump wobbles 2.4 s, then 1 s steady (build 38)
    c.trial.late_until = c.now + .06
    assert not any(w.flip_cmd for w in c.run(.2, "l0:0 left"))
    assert c.replies()[-1] == ["left", "status"]
    assert c.trial.actions.last_status == "settle"
    c.run(.5)
    assert c.trial.actions.last_status == "ready"


def test_opening_moves_from_full_pitch_keeps_the_follow_rate_limit(cockpit):
    from benibridge.standing_follow import FOLLOW_STEP

    c = cockpit
    previous = c.run(.5, "l-200:0", then="l-200:0")[-1]
    words = [previous] + c.run(.12)
    assert abs(previous.ch3 - (31 + fpv.NEUTRAL)) > FOLLOW_STEP
    assert all(abs(b.ch3 - a.ch3) <= FOLLOW_STEP for a, b in zip(words, words[1:]))
    assert words[-1].pack() == c.link.frames[fpv.NEUTRAL]


def test_releasing_the_tank_does_not_immediately_allow_a_flip(cockpit):
    c = cockpit
    assert c.run(.5, "l0:0", then="l0:0:t250:-250")[-1].ch1 != 1000
    words = c.run(1.6, "l0:0 forward")
    assert c.replies() == [["forward", "settle"]]
    assert all(w.ch0 == w.ch1 == 1000 and not w.flip_cmd for w in words)
    assert c.run(.06, "l0:0 forward")[-1].flip_cmd == 1


def test_pose_gap_ends_the_dance_even_if_the_picture_remains_live(cockpit):
    c = cockpit
    c.run(.5, "l0:0 dance")
    words = c.run(.5, first=None, then=None)
    assert all(w.pack() == c.link.frames[fpv.NEUTRAL] for w in words[-10:])
    assert all(w.pack() == c.link.frames[fpv.NEUTRAL] for w in c.run(.5))


@pytest.mark.parametrize("interruption", ["hold", "pause", "gap"])
def test_interrupted_menu_cannot_steer_towards_zero_yaw(cockpit, interruption):
    c = cockpit
    c.trial.yaw.value = 20.
    if interruption == "pause":
        c.runner.head(c.h.sign(f"pan1 {SID} pause".encode()), PEER, c.now)
    pose = "lhold" if interruption == "hold" else None
    words = c.run(.5, pose, then=pose)
    assert words and all(w.ch0 == w.ch1 == 1000 for w in words)
    assert c.trial.actions.still_since is None
    if interruption == "pause":
        c.runner.head(c.h.sign(f"pan1 {SID} resume".encode()), PEER, c.now)
    assert not any(w.jump_cmd for w in c.run(.8, "l0:0 jump"))
    assert c.trial.actions.last_status == "ready"


def test_paired_owner_link_counts_real_heartbeats_and_clears_on_close(tmp_path, runtime, monkeypatch):  # noqa: F811
    """In-memory owner session using the real FPV view and sender instead of PracticeLink."""
    import os
    from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey
    from benibridge.standing_nod import Watch
    from test_standing_nod import feed
    from test_standing_fpv import caps

    t = 0.
    monkeypatch.setattr("time.monotonic", lambda: t)
    monkeypatch.setattr("time.sleep", lambda _: None)
    transport, media = runtime
    view = fpv.FpvView(tmp_path)
    view.caps = caps()
    _, lead, gain = view.parse("FPV")
    view.audit(media)
    trial = view.make_trial(lead, gain)
    watch, h = Watch(), fpv.FpvHeadset(bytes(32), base=BASE)
    join(h)
    app, robot = X25519PrivateKey.generate(), X25519PrivateKey.generate()
    pair = os.urandom(16)
    received, to_robot, to_app = [], [], []
    link = view.link(to_robot.append, (app, pair, robot.public_key().public_bytes_raw()), watch, runtime)
    device = transport.FakeBeni(to_app.append, robot, app.public_key().public_bytes_raw(), pair)
    device.ucp.on_hb = lambda raw: received.append(media.RcHeartbeat.unpack(raw)) if len(raw) == 8 else None
    runner = fpv.FpvRunner(h, trial, watch, None, lambda: link, view.video, view.lag, view.focal)
    runner.link = link

    def exchange():
        for _ in range(30):
            if not to_robot and not to_app:
                return
            while to_robot:
                device.on_dgram(to_robot.pop(0))
            while to_app:
                link.receive(to_app.pop(0), t)
        pytest.fail("Transport did not settle")

    exchange()
    for i in range(1320):
        t = i * .005
        if i % 20 == 0:
            feed(watch, t)
        if i % 4 == 0:
            value = "l0:0" if t < 5 else "l0:0 left" if i == 1300 else MENU
            runner.head(answer(h, t, value), PEER, t)
        trial.last_picture = trial.yaw.last_good = t
        link.update(trial, t)
        exchange()
    assert received[-1].flip_cmd == 3
    assert all(w.ch0 == w.ch1 == 1000 and not w.jump_cmd for w in received)
    link.close()
    exchange()
    assert not any(w.flip_cmd or w.jump_cmd for w in received[-5:])


@pytest.mark.parametrize("name", ["jump", "forward", "back", "left", "right"])
def test_a_stunt_suspends_only_the_tilt_checks_for_its_window_then_waits_for_steady(cockpit, name):
    from benibridge import fpv_actions as fa
    c = cockpit
    c.run(.05, f"l0:0 {name}")
    assert c.link.standin.stunts == [name]
    began = c.now
    c.run(.6)                                        # mid-move: far beyond 25 and 8 degrees
    body = c.watch.feedback.latest[ROBOT][1]
    assert max(abs(body["pitch_angle"]), abs(body["roll_angle"])) > 250
    assert c.watch.problem(c.now) is None and not c.trial.reason
    c.run(fa.WINDOW[name] - .6)                       # the window is over: the stops are back
    assert c.watch.stunt_until <= c.now
    c.run(1.)
    assert c.trial.actions.holding(c.now)             # still wobbling or not yet a steady second
    c.run(2.5)
    assert not c.trial.reason, c.trial.reason
    assert c.trial.actions.last_status in ("settle", "ready")
    assert any("Beni steady after the move" in e[1] for e in c.trial.events)
    assert c.now - began < 7.


def test_the_stops_return_after_the_window(cockpit):
    from benibridge import fpv_actions as fa
    c = cockpit
    c.run(.05, "l0:0 jump")
    c.watch.stunt_until = c.now                       # the window is over
    c.watch.feedback.latest[ROBOT][1]["pitch_angle"] = 900
    assert c.watch.problem(c.now) is not None


def test_no_move_in_sport(cockpit):
    c = cockpit
    c.trial.gear = c.trial.base_gear = 2              # Sport as the whole run's gear: refused
    words = c.run(1., "l0:0 jump")
    assert not any(w.jump_cmd or w.flip_cmd for w in words)
    assert c.trial.actions.last_status == "gear"


def test_a_move_after_a_fast_push_goes_out_in_standard(cockpit):
    c = cockpit
    c.trial.gear, c.trial.base_gear = 2, 1            # left in Sport by a forward push
    c.trial.words.set_gear(2)
    c.run(.7)                                         # the Moves panel: back to Standard, settle
    assert c.trial.gear == 1 and c.trial.actions.last_status == "ready"
    words = c.run(.5, "l0:0 jump")
    stunts = [w for w in words if w.jump_cmd or w.flip_cmd]
    assert stunts and all(w.nav_flag == 1 for w in stunts)
    assert c.trial.gear == 1


def test_each_move_is_reported_with_the_status_rows_around_it(cockpit):
    c = cockpit
    c.run(.05, "l0:0 back")
    c.run(4.5)
    moves = c.trial.actions.moves_report(c.watch, c.runner, 0.)
    assert [m["move"] for m in moves] == ["back"] and moves[0]["result"] == "requested"
    assert moves[0]["steady_ms"] is not None and moves[0]["window_s"] == 3.
    assert max(abs(r[5]) for r in moves[0]["rows"]) > 250      # the stand-in's flip is in the rows
