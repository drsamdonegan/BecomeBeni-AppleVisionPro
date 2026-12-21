"""Allowlisted numerical observations from the paired preview. Never store payloads."""
from collections import Counter
import time

from .feedback import MODE, POWER, ROBOT

CAMERA = "device/status/camera/status"
PERF = "device/data/vt/perf_data"

STATUS = "device/cmd/vt/status_rsp"
FIELDS = {
    POWER: ("soc", "power_bits", "abnormal_flags"),
    CAMERA: ("vt_width", "vt_height", "vt_frame_rate", "vt_bitrate", "rec_state"),
    PERF: ("ucp_conn", "wifi_conn", "rssi", "tx_bitrate", "tx_throughput",
           "fps", "video_delay", "video_trans_mode"),
    STATUS: ("ready", "target_fps", "target_kbps", "target_resolution"),
}
LABEL = {POWER: "power", CAMERA: "camera", PERF: "performance", STATUS: "status_reply"}


class CameraStats:
    def __init__(self):
        from nebi.catalog.registry import CATALOG
        self.types = {t: CATALOG.get_proto_class(t.removeprefix("device")) for t in FIELDS}
        self.counts = Counter()
        self.ranges = {}
        self.perf = []
        self.preview_changes = []
        self.first = None
        self.power_samples = self.external_samples = self.charging_samples = 0
        self.result = {}

    def observe(self, topic, data, stamp):
        if self.first is None:
            self.first = stamp
        if topic not in FIELDS:
            return
        label = LABEL[topic]
        self.counts[label] += 1
        try:
            msg = self.types[topic].FromString(data)
            if not msg.HasField("data"):
                raise ValueError()
            row = {}
            for key in FIELDS[topic]:
                if msg.data.HasField(key):
                    value = int(getattr(msg.data, key))
                    lo, hi = self.ranges.get(key, (value, value))
                    self.ranges[key] = (min(lo, value), max(hi, value))
                    row[key] = value
            if topic == CAMERA and len(self.preview_changes) < 32:
                shape = [row.get(k) for k in ("vt_width", "vt_height", "vt_frame_rate")]
                if not self.preview_changes or self.preview_changes[-1][1:] != shape:
                    self.preview_changes.append([round((stamp-self.first)*1000), *shape])
            if topic == POWER and "power_bits" in row:
                self.power_samples += 1
                self.external_samples += int(bool(row["power_bits"] & 1))
                self.charging_samples += int(bool(row["power_bits"] & 2))
            if topic == PERF and len(self.perf) < 64:
                self.perf.append(dict(ms=round((stamp-self.first)*1000), **row))
        except Exception:
            self.counts[label + "_unreadable"] += 1

    def transport_summary(self, ucp):
        """The same observations for the passive viewer and supervised panel."""
        # Count incoming channel-1 headers separately from callbacks and pictures.
        # Heartbeat packets can have channel bits set too.
        headers = sum(n for flags, n in ucp.flag_counts.items()
                      if not flags & 0x10 and (flags >> 2) & 3 == 1)
        return dict(
            power_samples=self.power_samples, external_samples=self.external_samples,
            charging_samples=self.charging_samples,
            reports=dict(self.counts), ranges_raw=self.ranges, performance_raw=self.perf,
            preview_ms_width_height_fps=self.preview_changes,
            video_headers=headers, rc_hb_tx=ucp.st.get("rc_hb_tx", 0),
            received_datagrams=ucp.st.get("dgrams", 0), queued=len(ucp.rx_hold),
            delivery_errors=ucp.st.get("deliver_err", 0))

    def finish(self, viewer):
        self.result = dict(
            **self.transport_summary(viewer.core.ucp),
            authenticated=viewer.was_ready, status_requested=viewer.query_seq is not None,
            status_reply=viewer.status, start_requested=viewer.start_seq is not None,
            start_reply=viewer.start_result, key_requests=viewer.refreshes,
            video_segments=viewer.segments[1],
            other_media_segments=sum(viewer.segments.values())-viewer.segments[1],
            video_bytes=viewer.video_bytes, pictures=viewer.pictures,
            key_pictures=viewer.key_pictures,
            session_ms=None if viewer.auth_at is None else round(1000*(time.monotonic()-viewer.auth_at)))
        return self.result


STORAGE = "device/status/storage/status"
EXTRA = {
    CAMERA: ("camera_width", "camera_height", "current_mode", "current_profile_id",
             "rec_frame_rate", "recording_state"),
    STORAGE: ("msd_active", "internal_exported_to_host", "sd_status"),
}


class CameraDetails(CameraStats):
    """Numeric camera and storage state without requesting a health snapshot."""
    def __init__(self):
        from nebi.catalog.registry import CATALOG
        super().__init__()
        self.types.update({t: CATALOG.get_proto_class(t.removeprefix("device")) for t in EXTRA})
        self.rejected = 0

    def observe(self, topic, data, stamp):
        super().observe(topic, data, stamp)
        if topic not in EXTRA:
            return
        try:
            d = self.types[topic].FromString(data).data
            for name in EXTRA[topic]:
                if d.HasField(name):
                    value = int(getattr(d, name))
                    lo, hi = self.ranges.get(name, (value, value))
                    self.ranges[name] = min(lo, value), max(hi, value)
        except Exception:
            self.rejected += 1


class Discard:
    """Viewer flushes exactly once per assembled picture. Never retain its bytes."""
    def __init__(self):
        self.times = []

    def write(self, data):
        return len(data)

    def flush(self):
        self.times.append(time.monotonic())


def describe(stats, guard, times):
    result = stats.result.copy()
    now = time.monotonic()
    result["status_missing"] = [name for name, topic, age in (
        ("body", ROBOT, .26), ("mode", MODE, .26), ("power", POWER, 1.65))
        if not 0 <= now-guard.last.get(topic, -1e9) <= age]
    result["fault"] = guard.fault
    result["picture_span_ms"] = round(1000*(times[-1]-times[0])) if times else 0
    result["last_picture_age_ms"] = round((now-times[-1])*1000) if times else None
    result["max_picture_gap_ms"] = round(1000*max(
        (b-a for a, b in zip(times, times[1:])), default=0)) if times else None
    if not result.get("authenticated"):
        state = "No owner session"
    elif result["start_reply"] not in (None, 0):
        state = "Start declined"
    elif not result["video_headers"]:
        state = "No video channel packets"
    elif not result["video_segments"]:
        state = "Video packets received but not delivered"
    elif not times:
        state = "Video fragments without pictures"
    elif not result["key_pictures"]:
        state = "No key picture"
    elif (len(times) < 80 or result["picture_span_ms"] < 4000 or now-times[-1] > .5
          or result["max_picture_gap_ms"] > 500):
        state = "Sparse or interrupted pictures"
    else:
        state = "Sustained pictures"
    result["outcome"] = state
    return result
