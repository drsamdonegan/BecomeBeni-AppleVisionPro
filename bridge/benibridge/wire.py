"""Packet codecs for the headset <-> bridge protocol. See docs/PROTOCOL.md."""
from __future__ import annotations

import struct
from dataclasses import dataclass

MAGIC = 0x4642
VERSION = 1

TYPE_CONTROL = 1
TYPE_STATUS = 2
TYPE_VIDEO = 3
TYPE_FLASH = 5
TYPE_PREVIEW_PROGRESS = 6
TYPE_PANEL_RECEIPT = 7

FLAG_DEADMAN = 0x01
FLAG_ARMED = 0x02
FLAG_REQUEST_KEYFRAME = 0x04
FLAG_REQUEST_MANUAL_CAMERA = 0x08
FLAG_CAMERA_MODE_STATUS = 0x10
FLAG_INHIBIT_HEAD = 0x20
FLAG_POSE_GATE = 0x40
_CONTROL_FLAGS = (FLAG_DEADMAN | FLAG_ARMED | FLAG_REQUEST_KEYFRAME |
                  FLAG_REQUEST_MANUAL_CAMERA | FLAG_CAMERA_MODE_STATUS | FLAG_INHIBIT_HEAD |
                  FLAG_POSE_GATE)

CAMERA_UNKNOWN = 0
CAMERA_OTHER = 1
CAMERA_SWITCH_AVAILABLE = 2
CAMERA_SWITCH_PENDING = 3
CAMERA_MANUAL = 4
CAMERA_SWITCH_FAILED = 5
CAMERA_PITCH_UNVERIFIED = 6

ACTION_NONE = 0
ACTION_JUMP = 1
ACTION_FLIP_FORWARD = 2
ACTION_FLIP_BACK = 3
ACTION_FLIP_LEFT = 4
ACTION_FLIP_RIGHT = 5
VALID_ACTIONS = range(1, 6)

LINK_DISCONNECTED = 0
LINK_CONNECTING = 1
LINK_READY = 2
LINK_PREVIEW = 3
LINK_AIM_ONLY = 4

SAFETY_IDLE = 0
SAFETY_DRIVING = 1
SAFETY_WATCHDOG = 2

RESULT_NONE = 0
RESULT_REQUESTED = 1
RESULT_EXECUTED = RESULT_REQUESTED  # Version 1 name used by earlier Python clients.
RESULT_REFUSED_NOT_ARMED = 2
RESULT_REFUSED_SPEED = 3
RESULT_REFUSED_LOCKOUT = 4
RESULT_REFUSED_LINK = 5
RESULT_REFUSED_DEADMAN = 6

VIDEO_FLAG_KEYFRAME = 0x01
VIDEO_FLAG_RECEIPT = 0x02
MAX_FRAGMENT_PAYLOAD = 1200

_HEADER = struct.Struct("<HBB")
_CONTROL = struct.Struct("<HBBIQBBHhhhh")
_STATUS = struct.Struct("<HBBIQQBBHBBHHQ")
_VIDEO = struct.Struct("<HBBIHHBxQ")
_FLASH = struct.Struct("<HBBQ")
_PROGRESS = struct.Struct("<HBB7I")
_RECEIPT = struct.Struct("<HBBIIQIIB")

CONTROL_SIZE = _CONTROL.size  # 28
STATUS_SIZE = _STATUS.size  # 42
VIDEO_HEADER_SIZE = _VIDEO.size  # 22
FLASH_SIZE = _FLASH.size  # 12


class WireError(ValueError):
    pass


def packet_type(data: bytes) -> int:
    if len(data) < _HEADER.size:
        raise WireError("short packet")
    magic, version, ptype = _HEADER.unpack_from(data)
    if magic != MAGIC:
        raise WireError("bad magic")
    if version != VERSION:
        raise WireError(f"unsupported version {version}")
    return ptype


def _clamp_axis(v: int) -> int:
    return max(-1000, min(1000, int(v)))


def preview_progress(data: bytes) -> tuple[int, dict[str, int]]:
    """A numeric report from the viewer. Never a keepalive."""
    if len(data) != _PROGRESS.size or packet_type(data) != TYPE_PREVIEW_PROGRESS:
        raise WireError("invalid preview progress")
    _, _, _, seq, replies, frames, decoded, gpu, panel, ms = _PROGRESS.unpack(data)
    if not panel <= gpu <= decoded <= frames or (ms > 60000 and ms != 0xffffffff):
        raise WireError("invalid preview counts")
    return seq, dict(replies=replies, assembled=frames, decoded=decoded, uploads=gpu,
                     visible_updates=panel, median_ms=-1 if ms == 0xffffffff else ms)


@dataclass(frozen=True)
class PanelReceipt:
    seq: int
    frame_no: int
    bridge_rx_us: int
    elapsed_us: int
    round_trip_us: int
    hidden: bool

    @classmethod
    def decode(cls, data: bytes) -> "PanelReceipt":
        if len(data) != _RECEIPT.size or packet_type(data) != TYPE_PANEL_RECEIPT:
            raise WireError("invalid panel receipt")
        _, _, _, seq, frame, rx, elapsed, rtt, hidden = _RECEIPT.unpack(data)
        if not rx or not 0 < elapsed <= 2_000_000 or rtt > 220_000 or hidden > 1:
            raise WireError("invalid panel timing")
        return cls(seq, frame, rx, elapsed, rtt, bool(hidden))


@dataclass(frozen=True)
class Control:
    seq: int
    t_send_us: int
    flags: int = 0
    action_code: int = 0
    action_id: int = 0
    throttle: int = 0
    yaw: int = 0
    head_pan: int = 0
    head_tilt: int = 0

    @property
    def deadman(self) -> bool:
        return bool(self.flags & FLAG_DEADMAN)

    @property
    def armed(self) -> bool:
        return bool(self.flags & FLAG_ARMED)

    @property
    def request_keyframe(self) -> bool:
        return bool(self.flags & FLAG_REQUEST_KEYFRAME)

    def encode(self) -> bytes:
        return _CONTROL.pack(
            MAGIC, VERSION, TYPE_CONTROL,
            self.seq & 0xFFFFFFFF, self.t_send_us & 0xFFFFFFFFFFFFFFFF,
            self.flags & 0xFF, self.action_code & 0xFF, self.action_id & 0xFFFF,
            _clamp_axis(self.throttle), _clamp_axis(self.yaw),
            _clamp_axis(self.head_pan), _clamp_axis(self.head_tilt),
        )

    @classmethod
    def decode(cls, data: bytes, *, strict: bool = False) -> "Control":
        if packet_type(data) != TYPE_CONTROL or len(data) != CONTROL_SIZE:
            raise WireError("not a control packet")
        (_, _, _, seq, t_send, flags, code, aid, thr, yaw, pan, tilt) = _CONTROL.unpack(data)
        # A corrupt out-of-range packet must not become full-scale motion on the live bridge.
        if strict and (flags & ~_CONTROL_FLAGS or (code and code not in VALID_ACTIONS)
                       or any(abs(axis) > 1000 for axis in (thr, yaw, pan, tilt))):
            raise WireError("invalid control flags, action or axes")
        # Axes are clamped on decode too: never trust the sender with the range.
        return cls(seq, t_send, flags, code, aid,
                   _clamp_axis(thr), _clamp_axis(yaw), _clamp_axis(pan), _clamp_axis(tilt))


@dataclass(frozen=True)
class Status:
    last_seq: int = 0
    echo_t_send_us: int = 0
    bridge_time_us: int = 0
    link_state: int = LINK_DISCONNECTED
    safety_state: int = SAFETY_IDLE
    last_action_id: int = 0
    last_action_result: int = RESULT_NONE
    speed_cap_pct: int = 0
    video_width: int = 0
    video_height: int = 0
    flash_us: int = 0
    camera_mode: int | None = None

    def encode(self) -> bytes:
        data = _STATUS.pack(
            MAGIC, VERSION, TYPE_STATUS,
            self.last_seq & 0xFFFFFFFF, self.echo_t_send_us, self.bridge_time_us,
            self.link_state, self.safety_state, self.last_action_id & 0xFFFF,
            self.last_action_result, self.speed_cap_pct,
            self.video_width, self.video_height, self.flash_us,
        )
        return data if self.camera_mode is None else data + bytes([self.camera_mode])

    @classmethod
    def decode(cls, data: bytes) -> "Status":
        if packet_type(data) != TYPE_STATUS or len(data) not in (STATUS_SIZE, STATUS_SIZE + 1):
            raise WireError("not a status packet")
        return cls(*_STATUS.unpack_from(data)[3:], camera_mode=data[STATUS_SIZE] if len(data) > STATUS_SIZE else None)


@dataclass(frozen=True)
class VideoFragment:
    frame_no: int
    frag_index: int
    frag_count: int
    keyframe: bool
    bridge_rx_us: int
    payload: bytes
    request_receipt: bool = False

    def encode(self) -> bytes:
        return _VIDEO.pack(
            MAGIC, VERSION, TYPE_VIDEO, self.frame_no & 0xFFFFFFFF,
            self.frag_index, self.frag_count,
            (VIDEO_FLAG_KEYFRAME if self.keyframe else 0)
            | (VIDEO_FLAG_RECEIPT if self.request_receipt else 0), self.bridge_rx_us,
        ) + self.payload

    @classmethod
    def decode(cls, data: bytes) -> "VideoFragment":
        if packet_type(data) != TYPE_VIDEO or len(data) < VIDEO_HEADER_SIZE:
            raise WireError("not a video packet")
        (_, _, _, frame_no, idx, count, flags, rx) = _VIDEO.unpack_from(data)
        if count == 0 or idx >= count:
            raise WireError("bad fragment index")
        return cls(frame_no, idx, count, bool(flags & VIDEO_FLAG_KEYFRAME), rx,
                   bytes(data[VIDEO_HEADER_SIZE:]), bool(flags & VIDEO_FLAG_RECEIPT))


def fragment_frame(frame_no: int, data: bytes, keyframe: bool, bridge_rx_us: int,
                   max_payload: int = MAX_FRAGMENT_PAYLOAD, *, request_receipt=False) -> list[VideoFragment]:
    """Split one access unit into fragments that each fit in one UDP datagram."""
    if not data:
        return []
    count = (len(data) + max_payload - 1) // max_payload
    if count > 0xFFFF:
        raise WireError("frame too large")
    return [
        VideoFragment(frame_no, i, count, keyframe, bridge_rx_us,
                      data[i * max_payload:(i + 1) * max_payload], request_receipt)
        for i in range(count)
    ]


class Reassembler:
    """Reference receiver. The Swift VideoReassembler mirrors these rules."""

    def __init__(self) -> None:
        self._frame_no: int | None = None
        self._parts: dict[int, bytes] = {}
        self._count = 0
        self._keyframe = False
        self._identity = None
        self._last_delivered: int | None = None
        self.waiting_for_keyframe = True
        self.dropped = 0

    def push(self, frag: VideoFragment) -> tuple[bytes, bool] | None:
        """Returns (access_unit, keyframe) when a decodable frame completes."""
        if self._frame_no is not None and frag.frame_no != self._frame_no:
            if _older(frag.frame_no, self._frame_no):
                return None  # late fragment of an abandoned frame
            # A newer frame started while the current one was incomplete.
            self._abandon()
        if self._last_delivered is not None and not _older(self._last_delivered, frag.frame_no):
            return None  # duplicate of something already delivered
        if self._frame_no is None:
            self._frame_no = frag.frame_no
            self._parts = {}
            self._count = frag.frag_count
            self._keyframe = frag.keyframe
            self._identity = frag.bridge_rx_us, frag.request_receipt
        if (frag.frag_count != self._count or frag.keyframe != self._keyframe
                or self._identity != (frag.bridge_rx_us, frag.request_receipt)):
            self._abandon()
            return None
        self._parts[frag.frag_index] = frag.payload
        if len(self._parts) < self._count:
            return None
        data = b"".join(self._parts[i] for i in range(self._count))
        frame_no, keyframe = self._frame_no, self._keyframe
        self._frame_no = None
        self._parts = {}
        gap = self._last_delivered is not None and frame_no != (self._last_delivered + 1) & 0xFFFFFFFF
        self._last_delivered = frame_no
        if gap and not keyframe:
            self.waiting_for_keyframe = True
        if self.waiting_for_keyframe:
            if not keyframe:
                self.dropped += 1
                return None
            self.waiting_for_keyframe = False
        return data, keyframe

    def _abandon(self) -> None:
        self._frame_no = None
        self._parts = {}
        self.dropped += 1
        self.waiting_for_keyframe = True


def _older(a: int, b: int) -> bool:
    """True if 32-bit counter a is strictly older than b, allowing wrap."""
    return a != b and ((b - a) & 0xFFFFFFFF) < 0x80000000


def seq_newer(candidate: int, last: int) -> bool:
    return _older(last, candidate)


def encode_flash(flash_us: int) -> bytes:
    return _FLASH.pack(MAGIC, VERSION, TYPE_FLASH, flash_us)


def decode_flash(data: bytes) -> int:
    if packet_type(data) != TYPE_FLASH or len(data) != FLASH_SIZE:
        raise WireError("not a flash packet")
    return _FLASH.unpack(data)[3]
