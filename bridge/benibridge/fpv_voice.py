"""BecomeBeni voice: Listen to Beni and talk through it, on FPV's own owner session and FPV's
headset link (UDP 47818). Beni operations (audio op start/stop with a matching acknowledgement, 20 ms mono Opus
playback with seq 0 at each utterance, Beni's microphone on substream 2), without TLS, a code or
a second owner session.

Rules (coordinator's step 5 spec):
- Voice never stops driving or the look. Every voice fault turns voice off and, while Listen is
  still wanted, tries again 2 s later. Nothing here raises into the FPV loop.
- Talk audio is paced at 20 ms from the FPV loop; a frame older than 150 ms is dropped.
- Talk audio unacknowledged by Beni for 0.4 s: stop sending for 1 s (the queue is dropped).
- Between the headset and the Mac every audio frame is sealed with ChaCha20-Poly1305 under a key
  from the session key (a new key at each rejoin), with a counter that only goes up (replays and
  stale frames are dropped).
- Controls are the headset's wanted state, signed like every other packet and repeated until
  the Mac's 'voice' state line matches: "voice <listen 0|1> <mic off|held|open> <talk n>".
"""
from __future__ import annotations

import hmac
import math
import random
import struct
import threading
import time
from collections import deque
from pathlib import Path

from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305

TAG = b"bva1"
TALK, LISTEN = 0, 1           # direction: headset microphone to Beni / Beni's microphone to headset
FRAME = .020
MAX_AGE = .150
ACK_LIMIT, ACK_PAUSE = .4, 1.
RETRY = 2.
START_TIMEOUT, STOP_TIMEOUT = 5., 1.2
MICS = ("off", "held", "open")
HELD_LIMIT = 20.              # a held talk ends by itself (Codex's 20 s)


def voice_key(session_key: bytes) -> bytes:
    return hmac.digest(session_key, b"BeniFPV-voice-v1", "sha256")


def opus_ok(packet) -> bool:
    """20 ms of mono Opus at 48 kHz in one packet, 1..960 bytes (RFC 6716 TOC; the app's
    VoiceCodec.isVoicePacket makes the same check)."""
    if not isinstance(packet, (bytes, bytearray)) or not 0 < len(packet) <= 960:
        return False
    toc = packet[0]
    if toc & 4:
        return False                      # stereo
    config = toc >> 3
    if config < 12:
        samples = (480, 960, 1920, 2880)[config & 3]
    elif config < 16:
        samples = (480, 960)[config & 1]
    else:
        samples = (120, 240, 480, 960)[config & 3]
    code = toc & 3
    if code == 0:
        frames = 1
    elif code in (1, 2):
        frames = 2
    else:
        if len(packet) < 2:
            return False
        frames = packet[1] & 63
    return samples * frames == 960


class Sealer:
    """ChaCha20-Poly1305 frames for one headset session: b'bva1' dir counter(8) sealed-opus."""

    def __init__(self, session_key: bytes, sid: str):
        self.aead = ChaCha20Poly1305(voice_key(session_key))
        self.sid = sid.encode()
        self.sent = 0
        self.last = {TALK: -1, LISTEN: -1}

    def _nonce(self, direction, counter):
        return struct.pack(">IQ", direction, counter)

    def seal(self, direction, opus):
        self.sent += 1
        head = TAG + bytes([direction]) + struct.pack(">Q", self.sent)
        return head + self.aead.encrypt(self._nonce(direction, self.sent), bytes(opus), TAG + self.sid + head[4:5])

    def open(self, packet, direction):
        if len(packet) < 13 + 16 or packet[:4] != TAG or packet[4] != direction:
            return None
        counter = struct.unpack(">Q", packet[5:13])[0]
        if counter <= self.last[direction]:
            return None                       # a replay or a frame overtaken by a newer one
        try:
            opus = self.aead.decrypt(self._nonce(direction, counter), packet[13:], TAG + self.sid + packet[4:5])
        except Exception:
            return None
        self.last[direction] = counter
        return opus


def parse_want(parts):
    """'voice 1 open 7' from the headset, else None."""
    if len(parts) == 4 and parts[0] == "voice" and parts[1] in ("0", "1") and parts[2] in MICS \
            and parts[3].isdigit() and len(parts[3]) <= 9:
        return parts[1] == "1", parts[2], int(parts[3])
    return None


# ---- Beni's side -------------------------------------------------------------------------------

class OwnerVoice:
    """Beni's audio operations on FPV's owner session (StandingLink.core). The session forbids
    general requests; only these two operations go through AppCore underneath."""

    def __init__(self, link, media):
        from nebi.catalog.registry import CATALOG
        self.catalog = CATALOG
        self.core = link.core
        self.media = media
        self.base = next(c for c in type(self.core).__mro__ if c.__name__ == "AppCore")
        self.on_audio = None
        self.fragment = bytearray()
        self.sent = {}                # UCP sequence -> Mac time of each talk frame
        self.seq = 0
        before = self.core.ucp.on_media

        def receive(stream, data, flags=None):
            if before is not None:
                before(stream, data, flags)
            try:
                self._receive(stream, data, flags)
            except Exception:
                self.fragment.clear()
        self.core.ucp.on_media = receive

    @property
    def ready(self):
        return self.core.state == "ready" and self.core.ucp.connected

    def _receive(self, stream, data, flags):
        if stream != self.media.SUB_AUDIO or flags is None or not data or self.on_audio is None:
            return
        if len(self.fragment) + len(data) > 960:
            self.fragment.clear()
            return
        self.fragment.extend(data)
        if not flags & self.media.F_MORE:
            packet = bytes(self.fragment)
            self.fragment.clear()
            if opus_ok(packet):
                self.on_audio(packet)

    def operation(self, enabled):
        if not self.ready:
            raise RuntimeError("Beni owner session not ready")
        return self.base.request(self.core, "/cmd/audio/op", self.media.audio_op_data(0 if enabled else 1))

    def answer(self, seq):
        """True once Beni acknowledged, None while waiting; raises on a refusal."""
        sample = self.core.responses_raw.get(seq)
        if not sample or sample[0] != "device/cmd/audio/op_rsp":
            return None
        try:
            response = self.catalog.get_proto_class("/cmd/audio/op_rsp").FromString(sample[1])
            if response.header.seq_num != seq or not response.data.HasField("ret_code"):
                raise RuntimeError("Invalid Beni intercom response")
            if response.data.ret_code != 0:
                raise RuntimeError(f"Beni declined the intercom ({response.data.ret_code})")
            return True
        finally:
            self.forget(seq)

    def forget(self, seq):
        for table in (self.core.pending, self.core.responses, self.core.responses_raw):
            table.pop(seq, None)

    def begin_talk(self):
        self.seq = 0
        self.sent.clear()

    def play(self, opus, now):
        from .voice_robot import playback_message
        sn = self.core.ucp.snd_nxt
        self.base.put_plain(self.core, "app/data/audio/playback_data",
                            playback_message(opus, self.seq).SerializeToString())
        self.sent[sn] = now
        self.seq = (self.seq + 1) & 0xffff_ffff

    def unacked(self, now):
        """Seconds the oldest talk frame has waited for Beni's acknowledgement."""
        unacked = self.core.ucp.unacked
        for sn in [sn for sn in self.sent if sn not in unacked]:
            del self.sent[sn]
        return max((now - t for t in self.sent.values()), default=0.)

    def pump(self, now):
        pass


class PracticeVoice:
    """PRACTICE: the stand-in's microphone. Room tone with a chirp every 3 s and an echo of what
    the headset said about 0.36 s later, as Opus (nebi's encoder). Operations answer at once."""

    ECHO = 18

    def __init__(self, capture=None):
        from nebi.intercom import OpusEncoder
        self.encoder = OpusEncoder()
        self.heard = []                   # the latest live run's capture, played in a loop
        if capture is not None and Path(capture).exists():
            from .fpv_clean import read_capture
            try:
                self.heard = read_capture(capture)
            except OSError:
                self.heard = []
        self.fan = random.Random(7)
        self.hum = 0.
        self.on_audio = None
        self.active = False
        self.next = None
        self.frames = 0
        self.echo = deque()
        self.played = 0
        self.seqs = []
        self.ready = True
        self.refuse = False
        self.decoder = None
        self.decoded = self.undecodable = self.voiced = 0
        self.levels = []

    def operation(self, enabled):
        if self.refuse:
            raise RuntimeError("PRACTICE: the stand-in refused the intercom")
        self.active = enabled
        return "practice"

    def answer(self, seq):
        return True

    def forget(self, seq):
        pass

    def begin_talk(self):
        self.seqs.append(0)

    def play(self, opus, now):
        self.played += 1
        self.echo.append((now + self.ECHO * FRAME, bytes(opus)))
        self._measure(opus)

    def _measure(self, opus):
        """The headset's talk, decoded: proof the microphone's audio arrived and plays."""
        import math
        import struct
        try:
            if self.decoder is None:
                from nebi.intercom import OpusDecoder
                self.decoder = OpusDecoder()
            pcm = self.decoder.decode(bytes(opus))
        except Exception:
            self.undecodable += 1
            return
        n = len(pcm) // 2
        if not n:
            self.undecodable += 1
            return
        samples = struct.unpack(f"<{n}h", pcm[:n*2])
        rms = math.sqrt(sum(x*x for x in samples) / n) / 32768
        db = 20*math.log10(rms) if rms > 0 else -120.
        self.decoded += 1
        self.levels.append(db)
        if db > -45:
            self.voiced += 1

    def stats(self):
        lv = sorted(self.levels)
        return dict(talk_frames_decoded=self.decoded, talk_undecodable=self.undecodable,
                    talk_frames_with_sound=self.voiced,
                    talk_level_dbfs=dict(median=round(lv[len(lv)//2], 1), max=round(lv[-1], 1)) if lv else None)

    def unacked(self, now):
        return 0.

    def _tone(self, n):
        t0 = n * 960
        chirp = (n % 150) < 15
        out = bytearray()
        for i in range(960):
            t = (t0 + i) / 48000
            f = 600 + 1200 * ((n % 150) / 15) if chirp else 220
            v = (8000 if chirp else 300) * math.sin(2 * math.pi * f * t)
            # Beni's fan: filtered noise and a 120 Hz hum, for the noise control to work on
            self.hum = .97 * self.hum + .03 * self.fan.uniform(-1, 1)
            v += 1600 * self.hum + 500 * self.fan.uniform(-1, 1) + 650 * math.sin(2 * math.pi * 120 * t)
            out += struct.pack("<h", max(-32767, min(32767, int(v))))
        return bytes(out)

    def pump(self, now):
        if not self.active or self.on_audio is None:
            self.next = None
            return
        self.next = self.next or now
        while now >= self.next:
            if self.echo and self.echo[0][0] <= now:
                packets = [self.echo.popleft()[1]]
            elif self.heard:
                packets = [self.heard[self.frames % len(self.heard)]]
            else:
                packets = self.encoder.encode(self._tone(self.frames))
            self.frames += 1
            self.next += FRAME
            for packet in packets:
                self.on_audio(packet)


# ---- the voice of one FPV run --------------------------------------------------------------------

class FpvVoice:
    """Lives for the whole run (across Beni and headset reconnects). The supervisor calls
    attach() as each Beni segment opens, update() every loop and detach() when it ends."""

    def __init__(self, handset, send, clock=time.monotonic, log=print, noise=None, capture=None,
                 spawn=None):
        from . import fpv_clean
        self.handset = handset
        self.send = send              # send(packet, address)
        self.clock = clock
        self.log = log
        self.want = (False, "off", 0)     # listen, mic, talk number: the headset's wish
        self.talk_times = []              # Mac time of each talk frame from the headset
        self.beni_stats = None            # the stand-in's decode of the talk (PRACTICE)
        self.beni = None
        self.state = "off"            # off / starting / on / stopping / error
        self.detail = ""
        self.op = None                # (seq, deadline, enabled)
        self.retry_at = 0.
        self.mic = "off"              # the mic the Mac accepts talk from
        self.talk = 0
        self.held_since = None
        self.queue = deque(maxlen=5)  # (Mac arrival, opus)
        self.next_frame = None
        self.paused_until = 0.
        self.sealer = None
        self.key_of = None
        self.hearing_at = None
        self.counts = dict(heard=0, forwarded=0, talk_in=0, played=0, dropped_old=0,
                           ack_pauses=0, errors=0, retries=0, starts=0)
        self.events = []              # [Mac time, text]
        self.told = None
        # Beni noise: heard frames go through the cleaner (fail-open), sealed under send_lock
        # because cleaned frames come back on the helper's thread
        self.send_lock = threading.Lock()
        level = noise if noise in fpv_clean.LEVELS else fpv_clean.remembered()
        if noise in fpv_clean.LEVELS:
            fpv_clean.remember(noise)
        kw = {} if spawn is None else dict(spawn=spawn)
        self.cleaner = fpv_clean.Cleaner(self._deliver, level=level, clock=clock, **kw)
        self.cleaner.start()
        self.capture = fpv_clean.Capture(capture) if capture is not None else None

    # ---- the headset ------------------------------------------------------------------------
    def _session(self):
        h = self.handset
        if h.peer is None or h.sid is None:
            return None
        if self.key_of != (h.key, h.sid):
            self.sealer = Sealer(h.key, h.sid)
            self.key_of = (h.key, h.sid)
            self.queue.clear()
        return self.sealer

    def _from_headset(self, now):
        h = self.handset
        notes, h.voice_notes = getattr(h, "voice_notes", []), []
        for at, text in notes:
            self.events.append([round(at, 3), f"headset: {text}"])
        noise, h.noise_wants = getattr(h, "noise_wants", []), []
        for level in noise:
            if self.cleaner.set_level(level):
                from .fpv_clean import remember
                remember(level)
                self.events.append([round(now, 3), f"headset wants Beni noise {level}"])
                if level != "off":
                    self.cleaner.start()
        wants, h.voice_wants = getattr(h, "voice_wants", []), []
        for w in wants:
            if w != self.want:
                listen, mic, talk = w
                self.events.append([round(now, 3), f"headset wants listen {'on' if listen else 'off'},"
                                                   f" mic {mic} (talk {talk})"])
            self.want = w

    def _talk_in(self, now):
        h = self.handset
        packets, h.voice_in = getattr(h, "voice_in", []), []
        sealer = self._session()
        for data, peer in packets:
            if sealer is None or peer != h.peer:
                continue
            opus = sealer.open(data, TALK)
            if opus is None or not opus_ok(opus):
                continue
            self.counts["talk_in"] += 1
            mode = self.want[1] if self.want[1] in ("held", "open") else "off"
            self.counts["talk_in_" + mode] = self.counts.get("talk_in_" + mode, 0) + 1
            self.talk_times.append(now)
            if self.state == "on" and self.mic != "off" and now >= self.paused_until:
                self.queue.append((now, opus))

    def _to_headset(self, opus):
        sealer = self._session()
        if sealer is None or self.state != "on":
            return
        self.counts["heard"] += 1
        self.hearing_at = self.clock()
        if self.capture is not None:
            self.capture.add(opus)
        self.cleaner.heard(opus, self.hearing_at)

    def _deliver(self, opus):
        """One heard frame (cleaned or as it came) to the headset. Any thread."""
        with self.send_lock:
            sealer, peer = self.sealer, self.handset.peer
            if sealer is None or peer is None or self.key_of != (self.handset.key, self.handset.sid):
                return
            try:
                self.send(sealer.seal(LISTEN, opus), peer)
                self.counts["forwarded"] += 1
            except OSError:
                pass

    def line(self, now):
        """'voice <state> <mic> <talk> <hearing> <detail>' for the headset, about every 0.5 s."""
        hearing = int(self.hearing_at is not None and now - self.hearing_at < 1.)
        return f"voice {self.state} {self.mic} {self.talk} {hearing} {self.detail}".strip()[:150]

    def tell(self, now):
        h = self.handset
        if h.peer is None or h.sid is None:
            return
        text = self.line(now)
        if self.told is None or self.told[1] != text or now - self.told[0] >= .5:
            self.told = (now, text)
            try:
                self.send(h.sign(f"pan1 {h.sid} {text}".encode()), h.peer)
            except OSError:
                pass

    # ---- Beni -------------------------------------------------------------------------------
    def attach(self, beni):
        if beni is self.beni:
            return
        self.detach()
        self.beni = beni
        beni.on_audio = self._to_headset
        self.state, self.op = "off", None

    def detach(self, why="Beni link down"):
        beni, self.beni = self.beni, None
        if beni is not None and hasattr(beni, "stats"):
            self.beni_stats = beni.stats()
        if beni is not None:
            beni.on_audio = None
            if self.state in ("on", "starting"):
                try:
                    beni.forget(beni.operation(False))   # best effort; the session may be gone
                except Exception:
                    pass
        if self.state != "off":
            self.note(f"voice off: {why}")
        self.state, self.op, self.mic = "off", None, "off"
        self.queue.clear()
        self.next_frame = None
        self.detail = why if self.want[0] else ""

    def note(self, text):
        self.events.append([round(self.clock(), 3), text])
        self.log(f"  {text}")

    def fail(self, now, exc):
        self.counts["errors"] += 1
        text = str(exc)[:80] or type(exc).__name__
        self.note(f"voice fault: {text}; voice off, trying again in {RETRY:g} s")
        beni = self.beni
        if beni is not None and self.op is not None:
            beni.forget(self.op[0])
        self.state, self.op, self.mic, self.detail = "error", None, "off", text
        self.queue.clear()
        self.retry_at = now + RETRY

    def update(self, now):
        """Every FPV loop. Never raises."""
        try:
            self._update(now)
        except Exception as exc:
            self.fail(now, exc)
        try:
            self.tell(now)
        except Exception:
            pass

    def _update(self, now):
        self._from_headset(now)
        self.cleaner.expire(now)
        try:
            self._step(now)
        finally:
            self._talk_in(now)            # after the mic change, so an utterance's first frames count
        if self.beni is not None and self.state == "on":
            self._play(self.beni, now)

    def _step(self, now):
        listen, mic, talk = self.want
        beni = self.beni
        if beni is None:
            if self.state != "off":
                self.detach()
            return
        beni.pump(now)
        if self.op is not None:
            seq, deadline, enabled = self.op
            got = beni.answer(seq)
            if got:
                self.op = None
                self.state = "on" if enabled else "off"
                self.detail = ""
                self.note("listening to Beni" if enabled else "Beni's microphone off")
            elif now > deadline:
                self.op = None
                raise RuntimeError("No matching Beni intercom acknowledgement")
            return
        if self.state == "error":
            if not listen:
                self.state, self.detail = "off", ""
            elif now >= self.retry_at:
                self.counts["retries"] += 1
                self.state = "off"
            else:
                return
        if listen and self.state == "off" and beni.ready:
            self.counts["starts"] += 1
            self.op = (beni.operation(True), now + START_TIMEOUT, True)
            self.state, self.detail = "starting", ""
            return
        if not listen and self.state == "on":
            self.op = (beni.operation(False), now + STOP_TIMEOUT, False)
            self.state, self.mic = "stopping", "off"
            self.queue.clear()
            return
        if self.state != "on":
            return
        # the microphone: a new talk number with a mic starts an utterance at seq 0
        if mic == "held" and self.held_since is not None and now - self.held_since > HELD_LIMIT:
            mic = "off"
        if mic != "off" and (self.mic == "off" or talk != self.talk):
            beni.begin_talk()
            self.queue.clear()
            self.next_frame = None
            self.held_since = now if mic == "held" else None
            self.talk = talk
        if mic == "off" and self.mic != "off":
            self.queue.clear()
            self.held_since = None
        self.mic = mic

    def _play(self, beni, now):
        if self.mic == "off":
            return
        if beni.unacked(now) > ACK_LIMIT:
            if now >= self.paused_until:
                self.counts["ack_pauses"] += 1
                self.note(f"Beni slow to take talk audio: talk paused {ACK_PAUSE:g} s")
            self.paused_until = now + ACK_PAUSE
            self.queue.clear()
            self.next_frame = None
            return
        if now < self.paused_until:
            return
        if self.next_frame is None:
            if not self.queue:
                return
            self.next_frame = now
        if now < self.next_frame:
            return
        while self.queue and now - self.queue[0][0] > MAX_AGE:
            self.queue.popleft()
            self.counts["dropped_old"] += 1
        if self.queue:
            opus = self.queue.popleft()[1]
            beni.play(opus, now)
            self.counts["played"] += 1
            self._meter(opus)
            self.next_frame = max(self.next_frame + FRAME, now + .015)
        else:
            self.next_frame = None

    def _meter(self, opus):
        """The level of the talk Beni plays (after the headset's gain): log only, fail-open."""
        m = self.__dict__.setdefault("talk_meter", TalkMeter())
        m.add(opus)

    def talk_summary(self):
        """Talk frames from the headset in bursts (a gap over 0.5 s starts a new one)."""
        bursts, start, last = [], None, None
        for t in self.talk_times:
            if last is None or t - last > .5:
                if start is not None:
                    bursts.append([round(start, 3), round(last - start + FRAME, 2)])
                start = t
            last = t
        if start is not None:
            bursts.append([round(start, 3), round(last - start + FRAME, 2)])
        meter = self.__dict__.get("talk_meter")
        return dict(frames=len(self.talk_times), bursts=bursts[:50],
                    seconds=round(len(self.talk_times)*FRAME, 2),
                    level=meter.summary() if meter else None)

    def console_line(self):
        """A short piece of the console's once-a-second line."""
        listen, mic, _ = self.want
        return (f"voice {self.state} listen {'on' if listen else 'off'} mic {mic}"
                f" talk {self.counts.get('talk_in', 0)} heard {self.counts.get('heard', 0)}"
                f"  {self.cleaner.line()}")

    def close(self):
        self.cleaner.stop()
        if self.capture is not None:
            self.capture.close()

    def report(self):
        beni = self.beni
        stats = beni.stats() if beni is not None and hasattr(beni, "stats") else self.beni_stats
        return dict(counts=dict(self.counts), events=self.events[-200:], want=list(self.want),
                    state=self.state, talk=self.talk_summary(), practice_talk=stats,
                    noise=self.cleaner.report())


class TalkMeter:
    """Peak and RMS (dBFS) of each talk frame sent to Beni, decoded on the Mac. Speech frames
    (RMS above -45 dBFS) are summarised. Any decoder fault turns it off; it never raises."""
    SPEECH_DB = -45.

    def __init__(self):
        self.decoder = None
        self.off = False
        self.frames = self.speech = 0
        self.rms = []                 # speech frames only, at most 3000 kept
        self.peaks = []
        self.clipped = 0

    def add(self, opus):
        if self.off:
            return
        try:
            import math
            import struct
            if self.decoder is None:
                from nebi.intercom import OpusDecoder
                self.decoder = OpusDecoder()
            pcm = self.decoder.decode(bytes(opus))
            n = len(pcm) // 2
            if not n:
                return
            x = struct.unpack(f"<{n}h", pcm[:n*2])
            self.frames += 1
            peak = max(abs(v) for v in x) / 32768
            rms = math.sqrt(sum(v*v for v in x) / n) / 32768
            db = 20*math.log10(rms) if rms > 0 else -120.
            if db > self.SPEECH_DB:
                self.speech += 1
                if len(self.rms) < 3000:
                    self.rms.append(db)
                    self.peaks.append(20*math.log10(peak) if peak > 0 else -120.)
                if peak >= .999:
                    self.clipped += 1
        except Exception:
            self.off = True

    def summary(self):
        def q(v, f):
            v = sorted(v)
            return round(v[min(len(v)-1, int(f*len(v)))], 1) if v else None
        return dict(frames=self.frames, speech_frames=self.speech, clipped_frames=self.clipped,
                    speech_rms_dbfs=dict(median=q(self.rms, .5), p90=q(self.rms, .9)),
                    speech_peak_dbfs=dict(median=q(self.peaks, .5), max=q(self.peaks, 1.)),
                    meter_off=self.off)
