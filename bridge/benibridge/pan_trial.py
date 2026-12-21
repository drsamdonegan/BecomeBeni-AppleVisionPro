"""Two deliberate gestures, one brief head-rate pulse per side. No network I/O."""
from __future__ import annotations

from collections import Counter
import hmac
import re
import secrets

from .folded_status import Guard, Stop
from .pan_timing import PoseTiming

PORT = 47818
RX_LIMIT = .100
POSE_LIMIT = .145
PULSE = .160
STICK = 180  # thousandths of full range
MAX_FRAMES = 8


class Headset:
    """One ephemeral code, one sender and strictly advancing one-use challenges."""
    max_tenths = 250

    max_yaw_tenths = 900              # Beni Look: head yaw from Begin, either way

    def __init__(self, key: bytes, *, tracking=False, smooth=False, monitor=None, nod=False,
                 look=False):
        if (monitor is not None and not smooth) or (smooth and not tracking):
            raise ValueError("Inconsistent pan mode")
        if (nod or look) and (smooth or monitor is not None or (nod and look)):
            raise ValueError("Inconsistent pan mode")
        self.key = key
        # Standing nod answers carry head pitch, not yaw, with the "n" prefix.
        # Standing look answers carry "pitch:yaw" with the "l" prefix.
        self.tracking = tracking or nod or look
        self.prefix = "l" if look else "n" if nod else "v" if monitor else "s" if smooth else "t" if tracking else ""
        self.monitor = monitor
        self.rtt_ms = []
        self.peer = self.sid = None
        self.index = self.accepted = 0
        self.pending = {}
        self.timing = PoseTiming()
        self.extra_ids = set()

    def sign(self, body):
        return body + hmac.digest(self.key, body, "sha256")

    def ask(self, phase, now, *, extra=False):
        self.index += 1
        token = secrets.token_hex(12)
        self.pending = {k: v for k, v in self.pending.items() if now - v[1] <= RX_LIMIT}
        self.pending[self.index] = token, now
        if self.timing.replies:
            self.timing.asks.append((now, extra))
        if extra:
            self.extra_ids.add(self.index)
        return self.sign(f"pan1 {self.sid} ask {self.index} {token} {phase}".encode())

    def read(self, data, peer, now):
        if (not 32 < len(data) <= 220 or
                not hmac.compare_digest(data, self.sign(data[:-32]))):
            return
        parts = data[:-32].decode("ascii", "replace").split(" ")
        if len(parts) < 3 or parts[0] != "pan1":
            return
        if self.peer is None:
            if (parts[2:] == ["hello"] and re.fullmatch(
                    r"[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}", parts[1])):
                self.sid, self.peer = parts[1], peer
            return
        if peer != self.peer or parts[1] != self.sid:
            return
        if parts[2:] == ["stop"]:
            raise Stop("Stopped by headset")
        if len(parts) != 6 or parts[2] != "pose" or not parts[3].isdigit():
            return
        index = int(parts[3])
        token, sent = self.pending.get(index, (None, None))
        if index <= self.accepted:
            if self.timing.replies:
                self.timing.superseded += 1
            return
        if token != parts[4] or not 0 <= now-sent <= RX_LIMIT:
            if self.timing.replies:
                self.timing.expired += 1
            return
        self.accepted = index
        self.rtt_ms.append(round((now-sent)*1000, 1))
        if self.tracking:
            if not parts[5].startswith(self.prefix):
                raise Stop("Wrong Beni Pan mode. Check the headset build and start again.")
            parts[5] = parts[5][1:]
        if self.monitor:
            value, _, number = parts[5].partition(":")
            if not re.fullmatch(r"0|[1-9][0-9]{0,9}", number):
                raise Stop("Invalid camera receipt")
            self.monitor.receipt(int(number), now)
            parts[5] = value
        if parts[5] == "wait":
            return sent, None
        if parts[5] == "hold" and self.prefix in ("n", "l"):
            return sent, "hold"        # Beni Nod: head tracking briefly unavailable
        if self.prefix == "l":
            match = re.fullmatch(r"(-?[0-9]{1,3}):(-?[0-9]{1,3})", parts[5])
            if (not match or abs(int(match[1])) > self.max_tenths
                    or abs(int(match[2])) > self.max_yaw_tenths):
                raise Stop("Invalid head angle")
            self.timing.replies.append((sent, now, index in self.extra_ids))
            return sent, (int(match[1]), int(match[2]))
        if not re.fullmatch(r"-?[0-9]{1,3}", parts[5]) or abs(int(parts[5])) > self.max_tenths:
            raise Stop("Invalid head angle")
        self.timing.replies.append((sent, now, index in self.extra_ids))
        return sent, int(parts[5])


def words(media, *, smooth=False):
    """Precompute and audit the entire allowlist. Only the pan stick can vary."""
    result = {}
    for side in (range(-6, 7) if smooth else (0, -1, 1)):
        rate = side*(30 if smooth else STICK)
        word = media.heartbeat_from_controls(
            (0., 0., rate/1000), locked=True, paused=False, min_turn=True,
            nav_flag=1, ch2_live_when_locked=True).pack()
        # Keep folded, centred pitch/roll in stick mode, normal idle height,
        # avoidance on, no automatic jump, stunts, throttle or chassis yaw.
        expected = (1000 | 1000 << 11 | (1000 + rate) << 22 |
                    31 << 33 | 31 << 39 | 16 << 45 | 1 << 56 | 1 << 59 | 1 << 60)
        if word != expected.to_bytes(8, "little"):
            raise Stop("Unexpected folded control format")
        result[side] = word
    return result


class Trial:
    """No queue. A lost link, release during a nudge or clock stall ends the entire trial."""
    tracking = False
    smooth = False

    def prompt(self, now):
        return self.phase

    def __init__(self):
        self.phase = "wait"
        self.start = self.last = self.tick_at = self.hold = self.pulse = None
        self.yaw = self.candidate = 0
        self.counts = Counter()
        self.neutral_since = None
        self.sides = []

    def pose(self, stamp, yaw):
        if yaw is None:
            if self.start is not None:
                raise Stop("Headset disarmed")
            return
        if self.last is not None and not 0 < stamp-self.last <= POSE_LIMIT:
            raise Stop("Head tracking interrupted")
        if self.last is not None and abs(yaw-self.yaw) > 30 + 1600*(stamp-self.last):
            self.input_jump(stamp)
        if self.start is None:
            if abs(yaw) > 25:
                raise Stop("Face forward when beginning")
            self.start = stamp
            self.phase = "check"
        self.last, self.yaw = stamp, yaw

    def input_jump(self, stamp):
        raise Stop("Sudden tracking change")

    def _fresh_status(self, now, guard):
        """Check every live limit independently of the initial setup deadline."""
        if (self.tick_at is not None and not 0 <= now-self.tick_at <= .075):
            raise Stop("Mac loop interrupted")
        self.tick_at = now
        if not 0 <= now-self.last <= POSE_LIMIT:
            raise Stop("Headset angle expired")
        if now-self.start > 30:
            raise Stop("Thirty-second limit reached")
        return guard.ready(now)

    def ready(self, now, guard):
        if self.start is None:
            return False
        if not self._fresh_status(now, guard):
            self.hold = None
            self.phase = "check"
            if now-self.start > 9:
                raise Stop("No stable folded status within nine seconds")
            return False
        return True

    def tick(self, now, guard):
        if not self.ready(now, guard):
            return
        if self.phase == "check":
            self.phase = "center"
        if self.phase in ("center", "return"):
            if abs(self.yaw) > 25 or (self.phase == "return" and now-self.neutral_since < .55):
                self.hold = None
            elif self.hold is None:
                self.hold = self.last
            elif self.last-self.hold >= (1 if not self.sides else .5):
                guard.started = True
                self.phase = "turn" if not self.sides else ("otherL" if self.sides[0] == 1 else "otherR")
                self.hold = None
            return
        if self.phase in ("turn", "otherL", "otherR"):
            side = 1 if self.yaw >= 60 else -1 if self.yaw <= -60 else 0
            if not side or side in self.sides:
                self.hold = None
                self.candidate = 0
            elif self.hold is None or side != self.candidate:
                self.candidate, self.hold = side, self.last
            elif (self.last-self.hold >= .15 and now-self.last < .075
                  and self.counts[0] >= 5):
                self.sides.append(side)
                self.phase = "right" if side == 1 else "left"
                self.pulse, self.hold = now, None
            return
        if self.phase in ("left", "right"):
            if now-self.pulse >= PULSE or self.counts[self.sides[-1]] >= MAX_FRAMES:
                self.neutral_since = now
                self.phase = "return" if len(self.sides) == 1 else "settle"
            elif self.yaw*self.sides[-1] < 40:
                raise Stop("Turn released during nudge")
        if self.phase == "settle" and now-self.neutral_since >= .8:
            self.phase = "done"

    def command(self, now, guard):
        """Reread the clock at actual transmission. Never return a cached rate."""
        if not guard.started:
            return None
        self.tick(now, guard)
        side = 0
        if self.phase in ("left", "right"):
            if not 0 <= now-self.pulse < PULSE or now-self.last > .110:
                raise Stop("Motion input expired")
            side = self.sides[-1]
        self.counts[side] += 1
        return side
