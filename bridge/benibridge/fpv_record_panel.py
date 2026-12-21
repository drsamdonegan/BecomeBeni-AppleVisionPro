"""Single-use SD controls, independent of drive poses, the intercom and Moves."""


class RecordPanel:
    def __init__(self):
        self.number = 0                       # increasing across segments on this headset
        self.offers = {}
        self.tap = None
        self.device = None
        self.status = None
        self.tell_at = self.poll_at = 0.

    def interrupt(self):
        self.offers.clear()
        self.tap = self.status = None
        self.tell_at = self.poll_at = 0.
        if self.device is not None:
            self.device.interrupt()
            self.device = None

    def accept(self, number, verb, now):
        # Called only after verifying peer, session and signature. Consume all recent
        # offers together, so a double tap or a duplicated packet cannot toggle twice.
        offer = self.offers.get(number)
        if offer and verb == offer[0] and 0 <= now - offer[1] < 1.:
            self.tap = verb, now
            self.offers.clear()

    def update(self, headset, trial, recorder, now):
        if (not recorder or not headset.generation or not headset.peer or headset.paused
                or headset.last_heard is None or now - headset.last_heard >= 1.
                or trial.phase != "follow" or trial.reason or trial.practice
                or any(word == "sit" for _, word in headset.requests)):
            if self.device is not None:
                self.interrupt()
            return
        if self.device is not recorder:
            self.interrupt()
            self.device = recorder
        if not self.tap and now < self.poll_at:
            return
        self.poll_at = now + .05
        tap, self.tap = self.tap, None
        current, seconds = recorder.update(now)
        verb = {"ready": "start", "recording": "stop"}.get(current)
        if tap and tap[0] == verb and 0 <= now - tap[1] < .2:
            sent = recorder.request(verb == "start", now)
            trial.note(now, f"SD {verb} {'requested' if sent else 'declined'}")
            current, seconds = recorder.update(now)
            self.tell_at = 0.
        if current == "recording":
            self.seconds = seconds
        if current != self.status:
            if self.status == "recording":
                # log only: how long Beni reported recording to the card
                trial.note(now, f"SD recording ended after {getattr(self, 'seconds', 0)} s (Beni's count)")
            self.offers.clear()
            self.status = current
        elif now < self.tell_at:
            return
        self.tell_at = now + .25
        self.number += 1
        self.offers = {n: v for n, v in self.offers.items() if now - v[1] < 1.}
        if current in ("ready", "recording"):
            self.offers[str(self.number)] = ("start" if current == "ready" else "stop", now)
        msg = f"pan1 {headset.sid} record {self.number} {current} {seconds}"
        headset.outbox.append((headset.sign(msg.encode()), headset.peer))
