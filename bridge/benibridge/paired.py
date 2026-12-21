"""Read the authenticated owner's main HEVC stream. No drive, onboarding or gateway startup."""
from __future__ import annotations

import json
from collections import Counter
import os
from pathlib import Path
import signal
import socket
import stat
import sys
import time
from typing import BinaryIO

from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

from . import paired_runtime
from . import h265
from .robot_link.preview import MAX_FRAME


class OwnerSessionTimeout(RuntimeError):
    """The initial owner handshake did not finish within the connection deadline."""


def load_pair(path: Path):
    # Accept only a private local file deliberately selected by the operator.
    # No cloud login, capture of app traffic, lookup of other files or fallback identity.
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), "rb") as stream:
        info = os.fstat(stream.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_mode & 0o077 or info.st_size > 32768):
            raise ValueError("Use a private owner pairing file (mode 600)")
        try:
            values = json.load(stream)
            private = X25519PrivateKey.from_private_bytes(bytes.fromhex(values["identity_priv"]))
            pair_id = bytes.fromhex(values["pair_id"])
            public = bytes.fromhex(values["device_pub"])
            if len(pair_id) != 16 or len(public) != 32:
                raise ValueError
        except (KeyError, ValueError, TypeError):
            raise ValueError("Invalid Beni is Alive owner pairing") from None
        return private, pair_id, public


def _notice(message: str):
    print("Camera | " + message, file=sys.stderr, flush=True)


def video_data(name, **fields):
    """Use the published video message types without starting an RC client."""
    from nebi.catalog.registry import CATALOG
    from nebi.transport.zenoh_proto import normalize_proto_for_videotrans

    message = CATALOG.get_proto_class("/cmd/vt/" + name)()
    for field, value in fields.items():
        setattr(message.data, field, value)
    normalize_proto_for_videotrans(message.data)
    return message.data.SerializeToString()


def video_reply(core, seq, name, field):
    sample = core.responses_raw.get(seq)
    if not sample or sample[0] != "device/cmd/vt/" + name:
        return None
    from nebi.catalog.registry import CATALOG

    msg = CATALOG.get_proto_class("/cmd/vt/" + name).FromString(sample[1])
    if msg.header.seq_num != seq or not msg.data.HasField(field):
        return None
    return int(getattr(msg.data, field))


class PreviewStartup:
    """Shared video-only request order. Never request a key picture before readiness."""
    def __init__(self, core):
        self.core = core
        self.auth_at = None
        self.query_seq = self.start_seq = None
        self.status = self.start_result = None
        self.start_at = None
        self.stop_owed = False
        self.refreshes = 0
        self.last_refresh = None
        self.segments = Counter()
        self.pictures = self.key_pictures = self.video_bytes = 0

    def start_preview(self, now: float, *, allow_start=True):
        if self.query_seq is None:
            self.query_seq = self.core.query_video()
            _notice("Requested stream status.")
            return
        if self.status is None:
            self.status = self.core.reply(self.query_seq, "status_rsp", "ready")
            if self.status is not None:
                _notice(f"Stream status ready={self.status}.")
        # Give automatic streams a chance to arrive. Never switch an existing
        # working stream off on exit. A status response alone is not a frame.
        if allow_start and self.start_seq is None and not self.segments[1] and now - self.auth_at >= 1.2:
            self.start_seq = self.core.live_video(True)
            self.start_at = now
            self.stop_owed = self.status != 1
            _notice("Requested temporary live video.")
        self.check_start_reply()
        # Wait for the start response before requesting a picture. Some firmware
        # versions might deliver video without ever acknowledging start.
        active = self.segments[1] or self.start_result == 0 or (
            self.start_at is not None and now - self.start_at >= 1.5)
        if (self.status == 1 or active) and not self.key_pictures:
            if self.refreshes < 3 and (self.last_refresh is None or now - self.last_refresh >= 1.5):
                self.core.key_picture()
                self.refreshes += 1
                self.last_refresh = now
                _notice(f"Requested complete camera picture ({self.refreshes}/3).")

    def check_start_reply(self):
        if self.start_seq is not None and self.start_result is None:
            self.start_result = self.core.reply(self.start_seq, "set_mode_rsp", "ret_code")
            if self.start_result is not None:
                _notice(f"Live video response code={self.start_result}.")
                if self.start_result != 0:
                    self.stop_owed = False
                    raise RuntimeError("Beni declined live video")


class Viewer(PreviewStartup):
    """Owner-authenticated video only. No general request API, control hook or gateway."""

    def __init__(self, send, identity, output: BinaryIO | None, *, request_video: bool = False,
                 health_id: int | None = None, automatic_only: bool = False):
        if health_id is not None and (not request_video or type(health_id) is not int
                                      or not 0 < health_id < 2**48):
            raise ValueError("Invalid preview health query")
        if output is None and request_video:
            raise ValueError("Status-only sessions cannot request video")
        transport, media = paired_runtime.load()
        class CameraSession(transport.AppCore):
            def request(self, *args, **kwargs):
                raise RuntimeError("Robot requests disabled on paired preview")

            def put_plain(self, *args, **kwargs):
                raise RuntimeError("Robot writes disabled on paired preview")

            def _require_preview(self):
                if not request_video or self.state != "ready" or not self.ucp.connected:
                    raise RuntimeError("No authenticated live video permission")

            def query_active_faults(self):
                self._require_preview()
                if health_id is None or getattr(self, "_health_sent", False):
                    raise RuntimeError("No pending camera health query")
                self._health_sent = True
                from nebi.catalog.registry import CATALOG
                from nebi.transport.zenoh_proto import normalize_proto_for_videotrans
                message = CATALOG.get_proto_class("/status/hms/query_active")()
                message.data.filter_kind = message.data.module_id = 0
                message.data.request_id = health_id
                normalize_proto_for_videotrans(message.data)
                seq = super().request("/status/hms/query_active", message.data.SerializeToString(),
                                      topic="app/status/hms/query_active")
                self.pending.pop(seq, None)

            def query_video(self):
                self._require_preview()
                return super().request("/cmd/vt/status", video_data("status_req", version=1))

            def live_video(self, enabled: bool):
                self._require_preview()
                if automatic_only:
                    raise RuntimeError("Preview mode changes disabled during Pilot handoff")
                if type(enabled) is not bool:
                    raise ValueError("Only preview start and stop are supported")
                return super().request("/cmd/vt/set_mode", video_data("set_mode_req", mode=int(enabled)))

            def key_picture(self):
                self._require_preview()
                # This is a one-way publication, with no response to track.
                seq = super().request("/cmd/vt/req_iframe", video_data("req_iframe", version=1),
                                      topic="app/cmd/vt/req_iframe")
                self.pending.pop(seq, None)

            def reply(self, seq, name, field):
                return video_reply(self, seq, name, field)

        super().__init__(CameraSession(send, *identity, log=lambda _: None))
        if output is not None:
            self.core.ucp.on_media = self.receive
        self.frames = media.VideoReassembler(max_au=MAX_FRAME)
        self.more_bit = media.F_MORE
        self.output = output
        self.was_ready = False
        self.started = time.monotonic()
        self.request_video = request_video
        self.automatic_only = automatic_only
        self.health_id = health_id
        self.last_report = 0.0

    def report(self):
        if self.output is None:
            return
        _notice(f"Video segments={self.segments[1]} bytes={self.video_bytes} "
                f"pictures={self.pictures} keyframes={self.key_pictures} "
                f"other segments={sum(self.segments.values()) - self.segments[1]}.")

    def close(self):
        try:
            if self.stop_owed and self.core.state == "ready" and self.core.ucp.connected:
                self.stop_owed = False
                self.core.live_video(False)
                _notice("Requested end of temporary live video.")
        finally:
            self.report()
            self.core.close()

    def check(self):
        if self.core.ucp.hb_payload is not None or self.core.ucp.st.get("rc_hb_tx", 0):
            raise RuntimeError("Unexpected control capability, ending preview")
        if self.core.ucp.st.get("deliver_err", 0):
            raise RuntimeError("Dropped data during camera session, ending preview")
        if self.core.state == "ready" and self.core.ucp.connected:
            now = time.monotonic()
            if not self.was_ready:
                if self.output is None:
                    print("Owner session authenticated. Reading status only.", flush=True)
                else:
                    _notice("Owner session authenticated. Waiting for camera frames.")
                self.auth_at = self.last_report = now
            self.was_ready = True
            if self.request_video:
                self.start_preview(now, allow_start=not self.automatic_only)
                if self.health_id is not None and now - self.auth_at >= 3:
                    self.health_id = None
                    self.core.query_active_faults()
            if not self.key_pictures and now - self.last_report >= 4:
                self.report()
                self.last_report = now
        elif self.was_ready:
            raise RuntimeError("Lost paired session, ending preview")
        elif time.monotonic() - self.started > 8:
            raise OwnerSessionTimeout("No authenticated camera session. Check pairing and single-client ownership.")

    def receive(self, stream: int, data: bytes, flags: int | None = None):
        if self.core.state != "ready" or not self.core.ucp.connected:
            return
        self.segments[stream] += 1
        if stream != 1 or flags is None:
            return
        self.video_bytes += len(data)
        for picture in self.frames.push(data, bool(flags & self.more_bit), time.monotonic_ns()):
            if picture.data:
                self.pictures += 1
                if any(h265.is_irap(h265.nal_type(n)) for n in h265.split_nals(picture.data)):
                    self.key_pictures += 1
                self.output.write(len(picture.data).to_bytes(4, "big"))
                self.output.write(picture.data)
                self.output.flush()


def run(address: str, path: Path, output: BinaryIO | None, *, request_video: bool = False,
        observe=None, sample_seconds: float | None = None, stop_requested=None, receive_timing=None,
        preview_stats=None, health_id=None):
    from .server import private_ipv4

    os.environ.pop("BENI_DEBUG_UCP", None)
    ip = private_ipv4(address)
    if ip.is_loopback:
        raise ValueError("Use Beni's own LAN address")
    identity = load_pair(path)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((str(ip), 9007))
        sock.settimeout(0.02)
        if receive_timing is not None:
            from .receive_timing import ArrivalClock
            clock = ArrivalClock(sock)
        viewer = Viewer(sock.send, identity, output, request_video=request_video, health_id=health_id)
        if observe is not None:
            def on_sample(topic, payload):
                if viewer.core.state == "ready" and viewer.core.ucp.connected:
                    observe(topic, payload, time.monotonic())
            viewer.core.on_plain = on_sample
        viewer.check()
        viewer.core.start()
        next_tick = time.monotonic()
        try:
            while True:
                if stop_requested is not None and stop_requested():
                    return viewer.pictures
                try:
                    if receive_timing is None:
                        packet = sock.recv(65535)
                    else:
                        packet, arrived, read = clock.receive(sock)
                except socket.timeout:
                    packet = None
                if packet:
                    viewer.core.on_dgram(packet)
                    if receive_timing is not None:
                        receive_timing.packet(arrived, read, time.monotonic_ns(), viewer.pictures,
                                              len(viewer.core.ucp.rx_hold))
                viewer.check()
                if (sample_seconds is not None and viewer.auth_at is not None
                        and time.monotonic() - viewer.auth_at >= sample_seconds):
                    return viewer.pictures
                if time.monotonic() >= next_tick:
                    viewer.core.tick()
                    next_tick = time.monotonic() + 0.02
        finally:
            try:
                viewer.close()
            finally:
                if preview_stats is not None:
                    preview_stats.finish(viewer)


if __name__ == "__main__":
    # Let the ordinary close path release the one-client session on bridge shutdown.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(sys.argv[1], Path(sys.argv[2]), sys.stdout.buffer, request_video=sys.argv[3:] == ["--request-video"])
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from None
    except Exception:
        raise SystemExit("Paired camera session ended before a valid stream was available.") from None
