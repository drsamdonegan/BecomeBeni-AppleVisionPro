"""One paired owner connection for live HEVC and explicitly enabled intercom.

The session has no motion or provisioning API. Audio and video callbacks run
on the asyncio loop and must not block. The caller paces playback at 20 ms.
"""
from __future__ import annotations

import asyncio
from collections.abc import Callable
import os
from pathlib import Path
import socket
import time

from . import paired, paired_runtime
from .robot_link.preview import MAX_FRAME
from .server import private_ipv4

_START_TIMEOUT = 5.0
_STOP_TIMEOUT = 1.2
_HANDSHAKE_TIMEOUT = 8.0
_LINK_TIMEOUT = 1.0


def playback_message(opus: bytes, seq: int):
    """An AudioPlaybackData with actual byte length, no padding and no outer command header."""
    from nebi.catalog.registry import CATALOG
    from nebi.intercom import build_playback_fields

    message = CATALOG.get_proto_class("/data/audio/playback_data")()
    for name, value in build_playback_fields(opus, seq).items():
        setattr(message.data, name, value)
    return message


def _session(transport, media, send, identity):
    """Expose only temporary preview, one key picture and two intercom operations."""
    class Session(transport.AppCore):
        def request(self, *args, **kwargs):
            raise RuntimeError("General requests disabled on intercom")

        def put_plain(self, *args, **kwargs):
            raise RuntimeError("General publications disabled on intercom")

        @property
        def ready(self):
            return self.state == "ready" and self.ucp.connected

        def require_owner(self):
            if not self.ready:
                raise RuntimeError("Beni owner session lost")

        def query_video(self):
            self.require_owner()
            return super().request("/cmd/vt/status", paired.video_data("status_req", version=1))

        def reply(self, seq, name, field):
            return paired.video_reply(self, seq, name, field)

        def live_video(self, enabled):
            self.require_owner()
            if type(enabled) is not bool:
                raise ValueError("Invalid preview switch")
            return super().request("/cmd/vt/set_mode", paired.video_data("set_mode_req", mode=int(enabled)))

        def key_picture(self):
            self.require_owner()
            seq = super().request("/cmd/vt/req_iframe", paired.video_data("req_iframe", version=1),
                                  topic="app/cmd/vt/req_iframe")
            self.pending.pop(seq, None)

        def intercom(self, enabled):
            self.require_owner()
            if type(enabled) is not bool:
                raise ValueError("Invalid intercom switch")
            return super().request("/cmd/audio/op", media.audio_op_data(0 if enabled else 1))

        def play(self, opus, sequence):
            self.require_owner()
            message = playback_message(opus, sequence)
            super().put_plain("app/data/audio/playback_data", message.SerializeToString())

    return Session(send, *identity, log=lambda _: None)


class VoiceRobot(asyncio.DatagramProtocol):
    """Single-use. The camera can stay open across multiple opt-in intercom sessions."""

    def __init__(self, address: str, profile: Path, on_audio: Callable[[bytes], None],
                 on_video: Callable[[bytes], None]):
        ip = private_ipv4(address)
        if ip.is_loopback:
            raise ValueError("Use Beni's own LAN address")
        self._address, self._profile = str(ip), profile
        self._on_audio, self._on_video = on_audio, on_video
        self._core = self._udp = self._timer = None
        self._failed = None
        self._closing = False
        self._start = None
        self._stop_owed = self._active = False
        self._stop_lock = asyncio.Lock()
        self._fragment = bytearray()
        self._sequence = 0
        self._sent = {}

    async def __aenter__(self):
        if self._core is not None or self._closing:
            raise RuntimeError("Open a new Beni session")
        os.environ.pop("BENI_DEBUG_UCP", None)
        os.environ.pop("BENI_DEBUG", None)
        transport, self._media = paired_runtime.load()
        identity = paired.load_pair(self._profile)
        self._frames = self._media.VideoReassembler(max_au=MAX_FRAME)
        self._core = _session(transport, self._media, self._send, identity)
        self._core.ucp.on_media = self._receive
        self._preview = paired.PreviewStartup(self._core)
        loop = asyncio.get_running_loop()
        self._udp, _ = await loop.create_datagram_endpoint(
            lambda: self, remote_addr=(self._address, 9007), family=socket.AF_INET)
        try:
            self._core.start()
            self._tick()
            deadline = time.monotonic() + _HANDSHAKE_TIMEOUT
            while not self._core.ready:
                if self._failed:
                    raise RuntimeError(self._failed)
                if time.monotonic() >= deadline:
                    raise paired.OwnerSessionTimeout("Beni did not authenticate. Close Pilot and other viewers.")
                await asyncio.sleep(.01)
            self.check()
            self._preview.auth_at = time.monotonic()
            self._preview.start_preview(self._preview.auth_at)
            return self
        except BaseException:
            self._close()
            raise

    def _send(self, data):
        self._udp.sendto(data)

    def datagram_received(self, data, addr):
        if self._failed or self._udp is None:
            return
        try:
            # A queued packet after suspension must not revive an expired session.
            if self._preview.auth_at is not None:
                self.check()
            self._core.on_dgram(data)
            if self._preview.auth_at is not None:
                self.check()
        except Exception:
            self._failed = "Beni session lost or invalid media received"

    def error_received(self, exc):
        self._failed = "Beni Wi-Fi error"

    def connection_lost(self, exc):
        self._failed = "Beni Wi-Fi disconnected"

    def _tick(self):
        try:
            if self._preview.auth_at is not None:
                self.check()
                if not self._closing:
                    self._preview.start_preview(time.monotonic())
            self._core.tick()
        except Exception:
            self._failed = self._failed or "Beni preview or intercom disconnected"
            return
        self._timer = asyncio.get_running_loop().call_later(.02, self._tick)

    def check(self):
        if self._failed:
            raise RuntimeError(self._failed)
        if self._udp is None:
            raise RuntimeError("Beni session closed")
        self._core.require_owner()
        endpoint = self._core.ucp
        if endpoint.hb_payload is not None or endpoint.st.get("rc_hb_tx"):
            raise RuntimeError("Unexpected control capability on intercom")
        if endpoint.st.get("deliver_err"):
            raise RuntimeError("Beni media delivery failed")
        now = time.monotonic()
        if now - endpoint.last_rx > _LINK_TIMEOUT:
            raise RuntimeError("Beni stopped responding")
        # Reliable UCP would otherwise retry old speech after 500 ms. Never
        # skip a sequence number in its ordered stream. End the session instead.
        for sn, sent in tuple(self._sent.items()):
            if sn not in endpoint.unacked:
                del self._sent[sn]
            elif now - sent > .4:
                raise RuntimeError("Beni did not acknowledge voice data")

    def _valid(self, data):
        try:
            return (isinstance(data, bytes) and 0 < len(data) <= 960 and not data[0] & 4
                    and self._media.opus_packet_samples(data) == 960)
        except ValueError:
            return False

    def _receive(self, stream, data, flags=None):
        if not self._core.ready or self._closing or flags is None or not data:
            return
        more = bool(flags & self._media.F_MORE)
        if stream == self._media.SUB_VIDEO:
            self._preview.segments[1] += 1
            for frame in self._frames.push(data, more, time.monotonic_ns()):
                self._preview.key_pictures += int(frame.keyframe)
                self._on_video(frame.data)
        elif stream == self._media.SUB_AUDIO and self._active:
            if len(self._fragment) + len(data) > 960:
                raise ValueError("Invalid Beni audio size")
            self._fragment.extend(data)
            if not more:
                packet = bytes(self._fragment)
                self._fragment.clear()
                if self._valid(packet):
                    self._on_audio(packet)

    def request_keyframe(self):
        self.check()
        now = time.monotonic()
        previous = self._preview.last_refresh
        if self._preview.segments[1] and (previous is None or now - previous >= 1.0):
            self._core.key_picture()
            self._preview.last_refresh = now

    async def _operation(self, enabled: bool, token=None):
        from nebi.catalog.registry import CATALOG

        seq = self._core.intercom(enabled)
        deadline = time.monotonic() + (_START_TIMEOUT if enabled else _STOP_TIMEOUT)
        try:
            while True:
                self.check()
                if enabled and token is not self._start:
                    raise RuntimeError("Beni intercom start cancelled")
                sample = self._core.responses_raw.get(seq)
                if sample and sample[0] == "device/cmd/audio/op_rsp":
                    response = CATALOG.get_proto_class("/cmd/audio/op_rsp").FromString(sample[1])
                    if response.header.seq_num != seq or not response.data.HasField("ret_code"):
                        raise RuntimeError("Invalid Beni intercom response")
                    if response.data.ret_code != 0:
                        raise RuntimeError(f"Beni declined intercom operation ({response.data.ret_code})")
                    return
                if time.monotonic() >= deadline:
                    raise RuntimeError("No matching Beni intercom acknowledgement")
                await asyncio.sleep(.005)
        finally:
            self._core.pending.pop(seq, None)
            self._core.responses.pop(seq, None)
            self._core.responses_raw.pop(seq, None)

    async def start_audio(self):
        self.check()
        if self._active:
            return
        if self._closing or self._stop_owed:
            raise RuntimeError("Beni intercom operation in progress")
        token = self._start = object()
        # Even an unanswered or cancelled request may have enabled the mic.
        self._stop_owed = True
        try:
            await self._operation(True, token)
        except BaseException:
            if self._start is token:
                await self.stop_audio()
            raise
        self._sequence = 0
        self._active = True

    async def stop_audio(self):
        self._start = None
        self._active = False
        self._fragment.clear()
        async with self._stop_lock:
            if self._stop_owed:
                await self._operation(False)
                self._stop_owed = False

    def begin_talk(self):
        """A new utterance starts at zero so Beni resets its playback jitter buffer."""
        self.check()
        if not self._active:
            raise RuntimeError("Beni intercom is off")
        self._sequence = 0

    def send_audio(self, opus: bytes):
        self.check()
        if not self._active:
            raise RuntimeError("Beni intercom is off")
        if not self._valid(opus):
            raise ValueError("Expected one 20 ms mono Opus frame")
        sn = self._core.ucp.snd_nxt
        self._core.play(opus, self._sequence)
        self._sent[sn] = time.monotonic()
        self._sequence = (self._sequence + 1) & 0xffff_ffff

    def _close(self):
        self._closing = True
        if self._timer is not None:
            self._timer.cancel()
        try:
            if self._preview.stop_owed and self._core.ready:
                self._core.live_video(False)
        finally:
            try:
                self._core.close()
            finally:
                self._udp.close()
                self._udp = None

    async def __aexit__(self, exc_type, exc, tb):
        self._closing = True
        try:
            await self.stop_audio()
        finally:
            self._close()
