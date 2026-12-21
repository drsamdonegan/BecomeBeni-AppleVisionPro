"""The headset's signed Record button through to a simulated robot's SD camera."""
from types import SimpleNamespace

import pytest

from benibridge import standing_fpv as fpv
from test_fpv_actions import BASE, join
from test_fpv_recording import Camera, REQUEST, TRIGGER
from test_standing_fpv import PEER, SID
from test_standing_nod import runtime  # noqa: F401


class Panel:
    def __init__(self, runtime, version=2):
        self.cam = Camera(runtime)
        self.h = fpv.FpvHeadset(bytes(32), base=BASE)
        join(self.h)
        self.cam.camera(0., version=version)
        self.cam.card(0.)
        self.trial = SimpleNamespace(phase="follow", reason=None, practice=False, note=lambda *args: None)
        self.update(.01)

    def update(self, now):
        self.h.record_panel.update(self.h, self.trial, self.cam.rec, now)
        self.cam.exchange(now)

    def status(self):
        msg, peer = self.h.outbox[-1]
        assert msg == self.h.sign(msg[:-32]) and peer == PEER
        return msg[:-32].decode().split()[2:]

    def tap(self, number, verb, now):
        data = self.h.sign(f"pan1 {SID} record {number} {verb}".encode())
        assert self.h.read(data, PEER, now) is None
        return data


def test_signed_record_and_stop_without_any_change_to_driving(runtime):  # noqa: F811
    p = Panel(runtime)
    assert p.status() == ["record", "1", "ready", "0"]
    p.update(.3)
    first = p.tap(1, "start", .31)
    p.tap(2, "start", .32)
    p.update(.33)
    assert p.status()[2] == "starting"
    p.cam.respond(.34)
    p.cam.camera(.35, state=1, seconds=3)
    p.update(.4)
    assert p.status()[2:] == ["recording", "3"]
    p.h.read(first, PEER, .41)
    p.tap(p.status()[1], "start", .42)
    p.update(.43)
    assert len(p.cam.sent) == 1
    p.tap(p.status()[1], "stop", .45)
    p.update(.46)
    assert p.status()[2] == "stopping"
    p.cam.respond(.5, state=0)
    p.cam.camera(.51)
    p.update(.55)
    assert p.status()[2:] == ["ready", "0"]
    assert [(topic, msg.data.action) for topic, msg in p.cam.sent] == [(REQUEST, 1), (REQUEST, 2)]
    assert p.h.driving == p.h.releases == 0
    assert not p.h.requests


@pytest.mark.parametrize("why", ["forged", "peer", "stale", "session", "paused", "practice",
                                "stopped", "card", "delay", "wrong_verb", "old_offer"])
def test_no_start_from_bad_or_obsolete_headset_request(runtime, why):  # noqa: F811
    p = Panel(runtime)
    packet = p.h.sign(f"pan1 {SID} record 1 start".encode())
    if why == "forged":
        packet = packet[:-1] + bytes([packet[-1] ^ 1])
    elif why == "wrong_verb":
        packet = p.h.sign(f"pan1 {SID} record 1 stop".encode())
    elif why == "old_offer":
        p.cam.card(.02, storage_type=0)
        p.update(.09)
        p.cam.card(.10)
        p.update(.17)
    t = 1.1 if why == "stale" else .2
    p.h.read(packet, ("127.0.0.1", 5555) if why == "peer" else PEER, t)
    if why == "session":
        join(p.h, t, "b")
    if why == "paused":
        p.h.read(p.h.sign(f"pan1 {SID} pause".encode()), PEER, t)
    if why == "practice":
        p.trial.practice = True
    if why == "stopped":
        p.trial.phase = "end"
    if why == "card":
        p.cam.card(t, sd_status=0)
    p.update(t + (.25 if why == "delay" else .01))
    p.update(t + 1.)
    assert p.cam.sent == []


@pytest.mark.parametrize("interrupt", ["pause", "sit", "rejoin", "end", "silent"])
def test_no_legacy_trigger_after_segment_interruption(runtime, interrupt):  # noqa: F811
    p = Panel(runtime, version=1)
    p.tap(1, "start", .05)
    p.update(.06)
    assert p.cam.sent[0][0] == REQUEST
    if interrupt == "rejoin":
        join(p.h, .07, "b")
    elif interrupt == "end":
        p.trial.phase = "end"
    elif interrupt != "silent":
        p.h.read(p.h.sign(f"pan1 {SID} {interrupt}".encode()), PEER, .07)
    p.cam.respond(.1, state=0)
    p.update(1.2 if interrupt == "silent" else .2)
    assert not any(topic == TRIGGER for topic, _ in p.cam.sent)
