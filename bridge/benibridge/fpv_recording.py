"""Onboard SD recording over the existing FPV owner session. Never changes camera settings."""
from __future__ import annotations

from dataclasses import dataclass
import time

from .camera_stats import CAMERA, STORAGE

REPLY = "device/cmd/camera/record_rsp"
TIMEOUT = 80.  # Mondo camera service, both start and stop. Never retry or invert a timeout.
FRESH = 5.
ERRORS = {2: "busy", 3: "busy", 4: "storage", 10: "full", 12: "usb"}


@dataclass
class _Request:
    start: bool
    version: int
    seq: int
    identity: int
    sent: float
    admitted: bool = False


def _camera_state(camera):
    if camera is not None:
        if camera.HasField("recording_state"):
            return camera.recording_state
        if camera.HasField("rec_state"):
            return camera.rec_state
    return None


def _storage(data):
    if data is None:
        return "unknown"
    if data.msd_active:
        return "usb"
    if not data.HasField("sd_status"):
        return "unknown"
    if data.sd_status != 1:
        return {0: "missing", 2: "unmounted"}.get(data.sd_status, "storage")
    if not data.HasField("storage_type"):
        return "unknown"
    if data.storage_type != 1:
        return "internal" if data.storage_type == 0 else "storage"
    if data.sd_threshold_alert:
        return "full"
    if data.HasField("sd_total_space") and data.HasField("sd_used_space"):
        free = (data.sd_total_space - data.sd_used_space) * 1024  # KiB and decimal MB
        if free <= 0 or free < data.recording_min_free_space_mb * 1_000_000:
            return "full"
    return "ready"


class Recorder:
    """One per real owner session. Called synchronously on the existing control loop."""

    def __init__(self, link):
        from nebi.catalog.registry import CATALOG
        self.link = link
        self.types = {topic: CATALOG.get_proto_class(topic.removeprefix("device"))
                      for topic in (CAMERA, STORAGE, REPLY)}
        self.request_type = CATALOG.get_proto_class("/cmd/camera/record_req")
        self.unified_type = CATALOG.get_proto_class("/cmd/camera/unified_cmd")
        self.samples = {}
        self.pending = None
        self.identity = 0
        self.error = None
        self.sd_recording = False
        self.reply_seen = False
        before = link.core.on_plain

        def observe(topic, raw):
            if before is not None:
                before(topic, raw)
            if topic == REPLY:
                self.reply_seen = True
                return
            if topic not in (CAMERA, STORAGE) or not link.ready or link.received is None:
                return
            try:
                message = self.types[topic].FromString(raw)
                data = message.data if message.HasField("data") else None
            except Exception:
                data = None
            self.samples[topic] = (link.received, data)

        link.core.on_plain = observe

    def _live(self):
        return self.link.ready and not getattr(self.link, "closing", False)

    def _sample(self, topic, now):
        stamp, data = self.samples.get(topic, (-float("inf"), None))
        return data if 0 <= now - stamp <= FRESH else None

    def _state(self, now):
        camera = self._sample(CAMERA, now)
        if camera is None:
            return "unknown", 0
        if camera.record_response_version not in (1, 2):
            return "unsupported", 0
        state = _camera_state(camera)
        card = self._sample(STORAGE, now)
        if state == 1:
            # An SD recording can still be stopped if the card reports an error.
            if card is not None and card.HasField("storage_type"):
                self.sd_recording = card.storage_type == 1
            return ("recording" if self.sd_recording else "other"), min(65535, camera.rec_duration_s)
        self.sd_recording = False
        if state != 0:
            return ("busy" if state == 2 else "unknown"), 0
        return _storage(card), 0

    def _clear(self):
        req, self.pending = self.pending, None
        if req is not None:
            core = self.link.core
            for table in (core.pending, core.responses, core.responses_raw):
                table.pop(req.seq, None)

    def interrupt(self):
        """Revoke any unexecuted admission. No implicit Stop on a session change."""
        if self.pending is not None and self.pending.version == 1 and not self.pending.admitted:
            self._clear()

    def _fail(self, now, reason="failed"):
        self._clear()
        self.error = reason, now + 2.

    def request(self, start: bool, now: float) -> bool:
        """Submit once, only from a confirmed state. True means sent, not recorded."""
        if type(start) is not bool or self.pending or not self._live():
            return False
        if self.update(now)[0] != ("ready" if start else "recording"):
            return False
        try:
            from beni.transport.core import AppCore

            version = self._sample(CAMERA, now).record_response_version
            self.identity = max(self.identity + 1, time.time_ns() // 1_000_000)
            msg = self.request_type()
            msg.data.action = 1 if start else 2
            msg.data.request_id = self.identity
            seq = AppCore.request(self.link.core, "/cmd/camera/record", msg.data.SerializeToString())
            self.pending = _Request(start, version, seq, self.identity, now)
            return True
        except Exception:
            self._fail(now)
            return False

    def _legacy(self, req):
        """Version 1 only, following admission. The owner codec expects no header and all 16 fields."""
        from beni.transport.core import AppCore

        # nebi 0.2.0 transport/zenoh_bus.py HEADERLESS_TOPICS and domains/camera.py:
        # Beni's app bridge drops unified_cmd with a header or missing optional fields.
        msg = self.unified_type()
        for field in msg.data.DESCRIPTOR.fields:
            setattr(msg.data, field.name, 0)
        msg.data.cmd_type = 2
        msg.data.trigger_flags = 2 if req.start else 0
        msg.data.zoom_data = 10
        msg.data.ev_index = 9
        req.admitted = True
        AppCore.put_plain(self.link.core, "app/cmd/camera/unified_cmd", msg.SerializeToString())

    def _progress(self, now, state):
        req = self.pending
        if now - req.sent >= TIMEOUT:
            self._fail(now, "unknown")
            return
        # The camera broadcasts the actual state, including when a reply lags.
        cam = self._sample(CAMERA, now)
        if _camera_state(cam) == int(req.start) and self.samples[CAMERA][0] > req.sent:
            self._clear()
            return
        if req.admitted:
            return
        sample = self.link.core.responses_raw.get(req.seq)
        if not sample or sample[0] != REPLY:
            return
        self.link.core.responses_raw.pop(req.seq)
        self.link.core.responses.pop(req.seq, None)
        msg = self.types[REPLY].FromString(sample[1])
        data = msg.data
        if (msg.header.seq_num != req.seq or data.request_id != req.identity
                or data.action != (1 if req.start else 2) or not data.HasField("ret_code")):
            return
        if data.ret_code:
            self._fail(now, ERRORS.get(data.ret_code, "failed"))
            return
        if req.version == 2:
            # Never send a second command. A final reply is not evidence of which
            # medium is recording; wait for the camera and storage status.
            if not data.HasField("state") or data.state != (2 if req.start else 0):
                self._fail(now)
            else:
                req.admitted = True
            return
        # A version 1 reply is admission only. Recheck the destination, camera and
        # session before sending the one legacy trigger. Never queue a delayed start.
        if cam is None or cam.record_response_version != 1:
            self._fail(now, "unknown")
            return
        if state != ("ready" if req.start else "recording"):
            self._clear()
            return
        self._legacy(req)
        req.sent = now

    def update(self, now: float) -> tuple[str, int]:
        """Current cockpit status and elapsed formal recording time reported by Beni."""
        if not self._live():
            self._clear()
            self.samples.clear()
            self.sd_recording = False
            return "unknown", 0
        if self.reply_seen:
            # AppCore saves replies after on_plain. A reply can arrive long after
            # telemetry confirmed a transition. Discard only orphaned camera replies.
            self.reply_seen = False
            core = self.link.core
            for seq, (topic, _) in tuple(core.responses_raw.items()):
                if topic == REPLY and (self.pending is None or seq != self.pending.seq):
                    core.responses_raw.pop(seq)
                    core.responses.pop(seq, None)
        state, seconds = self._state(now)
        if self.pending is not None:
            try:
                self._progress(now, state)
            except Exception:
                self._fail(now)
        if self.pending is not None:
            return ("starting" if self.pending.start else "stopping"), seconds
        if self.error:
            reason, until = self.error
            if now < until:
                return reason, seconds
            self.error = None
        return state, seconds
