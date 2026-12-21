"""A stand-in Beni Nod for PRACTICE drills on the Mac: the same signed packets as the app.

Never used with a robot. It says hello, answers each challenge with a level head (or a hand push
while `push` is set), sends 'drive0' when the push ends, and counts the pictures it receives.
"""
from __future__ import annotations

import hmac
import socket
import struct
import time
import uuid

PORT = 47818


class FakeHeadset:
    """key: the 6-digit code's key (Beni Nod 7), or base= the provisioned base key (BecomeBeni:
    'pan2 hello', a session key from both nonces, rejoin from a new port with rejoin())."""

    def __init__(self, key, host, port=PORT, bind="0.0.0.0", base=None):
        self.base, self.bind_to = base, bind
        self.key, self.addr = key, (host, port)
        self.nonce = None
        self.welcomed = 0
        self.states = []              # (word, detail) the Mac sent
        self.sid = str(uuid.uuid4())
        self.family = socket.AF_INET6 if ":" in bind else socket.AF_INET
        self.sock = socket.socket(self.family, socket.SOCK_DGRAM)
        self.sock.bind((bind, 0))
        self.sock.setblocking(False)
        self.push = None              # (left mm, right mm) while both hands pinch
        self.pushing = False
        self.asks = self.pictures = self.answers = 0
        self.phases = []
        self.quiet = False            # a drill: the headset says nothing
        self.diag_at = 0.
        self.voice_lines = []         # the Mac's "voice ..." lines (state mic talk hearing detail)
        self.heard = []               # Beni's microphone frames, opened
        self.opts = {}                # the Mac's "opts" (walls, noise)
        self.waiting = False          # answer "lwait", as an app not begun
        self.sealer = None

    def sign(self, body):
        return body + hmac.digest(self.key, body, "sha256")

    def send(self, text):
        if not self.quiet:
            self.sock.sendto(self.sign(text.encode()), self.addr)

    def hello(self, began=False):
        if self.base is None:
            self.send(f"pan1 {self.sid} hello")
            return
        import secrets
        self.nonce = secrets.token_hex(16)
        body = f"pan2 hello {self.sid} {self.nonce}{' began' if began else ''}".encode()
        if not self.quiet:
            self.sock.sendto(body + hmac.digest(self.base, body, "sha256"), self.addr)

    def rejoin(self, new_port=True, began=False):
        """The app back after a lapse: a fresh socket (a new address) and a fresh hello."""
        if new_port:
            self.sock.close()
            self.sock = socket.socket(self.family, socket.SOCK_DGRAM)
            self.sock.bind((self.bind_to, 0))
            self.sock.setblocking(False)
        self.sid = str(uuid.uuid4())
        self.hello(began)

    def request(self, word):
        self.send(f"pan1 {self.sid} {word}")

    def _sealer(self):
        from .fpv_voice import Sealer
        if self.sealer is None or self.sealer.sid != self.sid.encode():
            self.sealer = Sealer(self.key, self.sid)
        return self.sealer

    def voice(self, listen, mic="off", talk=0):
        self.send(f"pan1 {self.sid} voice {int(listen)} {mic} {talk}")

    def talk(self, opus):
        """One sealed 20 ms frame from the headset's microphone."""
        from .fpv_voice import TALK
        if not self.quiet:
            self.sock.sendto(self._sealer().seal(TALK, opus), self.addr)

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if time.monotonic() >= self.diag_at:
                self.diag_at = time.monotonic() + .5
                held = 1 if self.push is not None else 0
                self.send(f"pan1 {self.sid} hdiag L1:{12 if held else 80}:{held}:0:{held}"
                          f" R1:{12 if held else 80}:{held}:0:{held} E0:0:0,0:0:0,0:0:0 P0 B0 D0 G0")
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                time.sleep(.002)
                continue
            self.handle(data)

    def handle(self, data):
        if data[:4] == b"bva1":
            from .fpv_voice import LISTEN
            opus = self._sealer().open(data, LISTEN)
            if opus is not None:
                self.heard.append(opus)
            return
        if data[:4] in (b"bpt2", b"bpt1", b"bpv1") or len(data) > 220:
            self.pictures += 1
            return
        if self.base is not None and data.startswith(b"pan2 welcome ") and len(data) > 32:
            if hmac.compare_digest(data, data[:-32] + hmac.digest(self.base, data[:-32], "sha256")):
                parts = data[:-32].decode().split(" ")
                if len(parts) == 5 and parts[2] == self.sid and parts[3] == self.nonce:
                    from .standing_fpv import session_key
                    self.key = session_key(self.base, self.nonce, parts[4])
                    self.sealer = None
                    self.welcomed += 1
            return
        if len(data) <= 32 or not hmac.compare_digest(data, self.sign(data[:-32])):
            return
        parts = data[:-32].decode("ascii", "replace").split(" ")
        if len(parts) >= 6 and parts[2] == "voice":
            self.voice_lines.append(parts[3:])
            return
        if len(parts) >= 3 and parts[2] == "opts":
            self.opts = dict(f.split("=", 1) for f in parts[3:] if "=" in f)
            return
        if len(parts) >= 4 and parts[2] == "state":
            got = (parts[3], " ".join(parts[4:]))
            if not self.states or self.states[-1] != got:
                self.states.append(got)
            return
        if len(parts) == 6 and parts[2] == "ask" and not self.quiet:
            self.asks += 1
            phase = parts[5]
            if not self.phases or self.phases[-1] != phase:
                self.phases.append(phase)
            if self.waiting:
                answer = "lwait"
            elif self.push is not None:
                answer = f"l0:0:t{self.push[0]}:{self.push[1]}"
                self.pushing = True
            else:
                answer = "l0:0"
                if self.pushing:
                    self.send(f"pan1 {self.sid} drive0")
                    self.pushing = False
            self.send(f"pan1 {self.sid} pose {parts[3]} {parts[4]} {answer}")
            self.answers += 1

    def stop(self):
        self.send(f"pan1 {self.sid} stop")

    def close(self):
        self.sock.close()


def picture_tag(data):
    """(index, flags) of a bpt2 picture tag, or None."""
    if data[:4] != b"bpt2" or len(data) < 23:
        return None
    _, index, _, _, _, _, flags = struct.unpack(">4sIiiIHB", data[:23])
    return index, flags
