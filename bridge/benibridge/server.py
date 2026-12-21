"""UDP server: headset control in, status and video out, robot link behind it."""
from __future__ import annotations

import argparse
import asyncio
import contextlib
import ipaddress
import logging
import socket
import time
from dataclasses import replace
from pathlib import Path

from . import wire
from .robot_link.base import RobotLink
from .robot_link.drive_sim import DriveSimLink
from .robot_link.mock import MockRobotLink
from .robot_link.preview import PreviewLink, check_preview
from .robot_link.resilient import ResilientPreview
from .robot_link.sdk import SDKRobotLink
from .safety import SafetyConfig, SafetyController

log = logging.getLogger("benibridge")

DEFAULT_PORT = 47800
STICK_HZ = 50
STATUS_HZ = 10
CLIENT_TIMEOUT_S = 2.0
SERVICE_TYPE = "_benifpv._udp.local."
PeerAddress = tuple[str, int] | tuple[str, int, int, int]


def now_us() -> int:
    return time.time_ns() // 1000


def private_ipv4(value: str) -> ipaddress.IPv4Address:
    ip = ipaddress.IPv4Address(value)
    if not (ip.is_loopback or any(ip in ipaddress.IPv4Network(net) for net in
                                 ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))):
        raise ValueError("Use the headset's private LAN IPv4 address")
    return ip


def _control_state(link: RobotLink) -> int:
    """A link must explicitly opt in to commands even when it reports ready."""
    state = link.state()
    if state in (wire.LINK_READY, wire.LINK_AIM_ONLY):
        if not link.permits_motion():
            return wire.LINK_PREVIEW
        if not link.is_ready():
            return wire.LINK_CONNECTING
    return state


class Bridge(asyncio.DatagramProtocol):
    def __init__(self, link: RobotLink, safety: SafetyController, headset_ip: str | None = None,
                 stats: dict[str, int] | None = None) -> None:
        self._headset_ip = headset_ip
        self.link = link
        self.safety = safety
        self.transport: asyncio.DatagramTransport | None = None
        self.client: PeerAddress | None = None
        self.headset_joined = asyncio.Event()
        self._client_seen = 0.0
        self._minimum_transit_offset: float | None = None
        self._frame_no = 0
        self._video_size = (0, 0)
        self._flash_us = 0
        self._keyframe_wanted = False
        self._camera_mode_peer = False
        self._pose_gate_peer = False
        self._mode_request_held = False
        self.stats = stats if stats is not None else {}
        self.stats.update(control_rx=0, control_bad=0, frames_tx=0, keyframes_tx=0,
                          fragments_tx=0, key_requests_rx=0, datagrams_rx=0,
                          other_address=0, non_neutral=0)

    # -- datagram protocol --------------------------------------------
    def _peer_can_control(self) -> bool:
        # Earlier headsets kept sending aim while video was stale. Only the mock
        # may act on those legacy packets. The flag is a capability, not authentication.
        return self.link.permits_motion() and (self._pose_gate_peer or isinstance(self.link, MockRobotLink))

    def _peer_state(self) -> int:
        state = _control_state(self.link)
        if not self._peer_can_control() and state in (wire.LINK_READY, wire.LINK_AIM_ONLY):
            return wire.LINK_PREVIEW
        return state

    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self.transport = transport  # type: ignore[assignment]

    def datagram_received(self, data: bytes, addr: PeerAddress) -> None:
        self.stats["datagrams_rx"] += 1
        try:
            ptype = wire.packet_type(data)
            if ptype == wire.TYPE_CONTROL:
                if self._headset_ip and addr[0].removeprefix("::ffff:") != self._headset_ip:
                    self.stats["other_address"] += 1
                    return
                self._on_control(wire.Control.decode(data, strict=True), addr)
            elif ptype in (wire.TYPE_PREVIEW_PROGRESS, wire.TYPE_PANEL_RECEIPT):
                if (isinstance(self.link, ResilientPreview) and addr == self.client
                        and time.monotonic() - self._client_seen < self.safety.cfg.watchdog_s):
                    try:
                        if ptype == wire.TYPE_PANEL_RECEIPT:
                            receipt = wire.PanelReceipt.decode(data)
                            if (self.link.panel_probe is not None and
                                    (self.safety.last_seq - receipt.seq) % (2**32) <= 5):
                                self.link.panel_probe.receive(receipt, now_us())
                            return
                        seq, progress = wire.preview_progress(data)
                    except wire.WireError:
                        return
                    if (self.safety.last_seq - seq) % (2**32) <= 5:
                        self.stats.update(progress)
            elif ptype == wire.TYPE_FLASH and addr[0] in ("127.0.0.1", "::1", "::ffff:127.0.0.1"):
                self._flash_us = wire.decode_flash(data)
        except wire.WireError:
            self.stats["control_bad"] += 1
            if addr == self.client:
                self.safety.require_neutral_release()
                self._camera_mode_peer = False

    def _on_control(self, pkt: wire.Control, addr: PeerAddress) -> None:
        now = time.monotonic()
        continuing = self.client == addr and now - self._client_seen < self.safety.cfg.watchdog_s
        if self.client != addr:
            if self.client is not None and now - self._client_seen < CLIENT_TIMEOUT_S:
                return  # one headset at a time
            # A held or displaced first control cannot claim the endpoint, sequence
            # baseline or transit-clock baseline of a new operator.
            if pkt.deadman or pkt.armed or pkt.action_code or pkt.throttle or pkt.yaw:
                self.stats["non_neutral"] += 1
                return
            log.info("headset connected from %s:%d", *addr[:2])
            self.client = addr
            self.safety.reset_client()
            self._minimum_transit_offset = None
            self._keyframe_wanted = True
        if not self.safety.accepts_sequence(pkt.seq):
            return
        # Subtract the session's smallest observed transit time. The headset clock
        # has a different origin. A queued packet can still have a newer sequence.
        offset = now - pkt.t_send_us / 1_000_000
        if self._minimum_transit_offset is not None:
            if (pkt.t_send_us <= self.safety.last_t_send_us
                    or abs(offset - self._minimum_transit_offset) >= self.safety.cfg.watchdog_s):
                self.safety.require_neutral_release()
                self._camera_mode_peer = False
                return
        if self._minimum_transit_offset is None or offset < self._minimum_transit_offset:
            self._minimum_transit_offset = offset
        transit_age_s = offset - self._minimum_transit_offset
        self._client_seen = now
        self.stats["control_rx"] += 1
        self.headset_joined.set()
        self._pose_gate_peer = bool(pkt.flags & wire.FLAG_POSE_GATE)
        supports_mode = bool(pkt.flags & wire.FLAG_CAMERA_MODE_STATUS)
        request_mode = bool(pkt.flags & wire.FLAG_REQUEST_MANUAL_CAMERA)
        if isinstance(self.link, ResilientPreview) and self.link.look is not None:
            # Isolated to a local pixel crop. The paired camera process has no input pipe.
            if (request_mode or pkt.flags & wire.FLAG_INHIBIT_HEAD or pkt.deadman or pkt.armed
                    or pkt.action_code or pkt.throttle or pkt.yaw):
                self.link.look.update(0, 0, now)
            else:
                self.link.look.update(pkt.head_pan, pkt.head_tilt, now)
        switch_requested = (continuing and supports_mode and self._camera_mode_peer and request_mode
                and not self._mode_request_held and not pkt.deadman and not pkt.armed
                and self._peer_can_control() and not pkt.flags & wire.FLAG_INHIBIT_HEAD
                and not any((pkt.throttle, pkt.yaw, pkt.head_pan, pkt.head_tilt, pkt.action_code))
                and self.link.camera_mode() in (wire.CAMERA_SWITCH_AVAILABLE, wire.CAMERA_SWITCH_FAILED))
        self._camera_mode_peer = supports_mode and self._peer_can_control()
        self._mode_request_held = request_mode
        if pkt.request_keyframe:
            self.stats["key_requests_rx"] += 1
            self._keyframe_wanted = True
        if request_mode:
            # Mode packets never move the robot or count as the fresh release after a transition.
            pkt = replace(pkt, flags=pkt.flags & ~(wire.FLAG_DEADMAN | wire.FLAG_ARMED),
                          throttle=0, yaw=0, head_pan=0, head_tilt=0, action_code=0)
        state = self._peer_state()
        if state == wire.LINK_AIM_ONLY:
            pkt = replace(pkt, flags=pkt.flags & ~(wire.FLAG_DEADMAN | wire.FLAG_ARMED),
                          throttle=0, yaw=0)
        ready = state in (wire.LINK_READY, wire.LINK_AIM_ONLY) and not request_mode
        action = self.safety.on_control(pkt, now, ready, transit_age_s=transit_age_s,
                                        action_allowed=state == wire.LINK_READY and self.link.allows_action())
        if switch_requested:
            self.link.request_manual_camera()
        if action is not None:
            try:
                self.link.send_action(action)
            except Exception:
                self.safety.last_action_result = wire.RESULT_REFUSED_LINK
                log.exception("adapter refused action %d (id %d)", action, pkt.action_id)
            else:
                log.info("action %d requested (id %d)", action, pkt.action_id)

    # -- loops ---------------------------------------------------------
    def _stick_tick(self) -> None:
        state = _control_state(self.link)
        ready = state in (wire.LINK_READY, wire.LINK_AIM_ONLY)
        out = self.safety.output(time.monotonic(), ready)
        if not ready:
            return
        if out.inhibited:
            self.link.stop()
        elif state == wire.LINK_AIM_ONLY:
            self.link.send_sticks(0, 0, out.head_pan, out.head_tilt)
        else:
            self.link.send_sticks(out.throttle, out.yaw, out.head_pan, out.head_tilt)

    async def stick_loop(self) -> None:
        period = 1.0 / STICK_HZ
        next_t = time.monotonic()
        while True:
            self._stick_tick()
            # Skip missed ticks after a stall instead of replaying a burst of stick writes.
            next_t = max(next_t + period, time.monotonic())
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))

    async def status_loop(self) -> None:
        while True:
            await asyncio.sleep(1.0 / STATUS_HZ)
            if self.client and time.monotonic() - self._client_seen > CLIENT_TIMEOUT_S:
                log.info("headset timed out")
                self.client = None
            if not self.client or not self.transport:
                continue
            s = self.safety
            state = self._peer_state()
            mode = self.link.camera_mode() if self._peer_can_control() else wire.CAMERA_UNKNOWN
            self.transport.sendto(wire.Status(
                last_seq=s.last_seq, echo_t_send_us=s.last_t_send_us, bridge_time_us=now_us(),
                link_state=state, safety_state=s.state,
                last_action_id=s.last_action_id, last_action_result=s.last_action_result,
                speed_cap_pct=round(s.cfg.speed_cap * 100) if state == wire.LINK_READY else 0,
                video_width=self._video_size[0], video_height=self._video_size[1],
                flash_us=self._flash_us,
                camera_mode=mode if self._camera_mode_peer else None,
            ).encode(), self.client)

    async def video_loop(self) -> None:
        async for frame in self.link.video_frames():
            rx = frame.bridge_rx_us if frame.bridge_rx_us is not None else now_us()
            if frame.width:
                self._video_size = (frame.width, frame.height)
            if self._keyframe_wanted:
                self.link.request_keyframe()
                self._keyframe_wanted = False
            if not self.client or not self.transport:
                continue
            self._frame_no = (self._frame_no + 1) & 0xFFFFFFFF
            probe = self.link.panel_probe if isinstance(self.link, ResilientPreview) else None
            if probe is not None:
                probe.sent(self._frame_no, rx, now_us())
            for frag in wire.fragment_frame(self._frame_no, frame.data, frame.keyframe, rx,
                                            request_receipt=probe is not None):
                self.transport.sendto(frag.encode(), self.client)
                self.stats["fragments_tx"] += 1
            self.stats["frames_tx"] += 1
            self.stats["keyframes_tx"] += int(frame.keyframe)
            if self.stats["frames_tx"] == 1:
                log.info("First video frame sent. Check the picture on Vision Pro.")


def make_link(args: argparse.Namespace) -> RobotLink:
    if args.link == "drive-sim":
        return DriveSimLink()
    if args.link != "mock" and not args.check_preview and not args.headset_ip:
        raise SystemExit("Use --check-preview for a local decode, or --headset-ip for your Vision Pro")
    if args.link == "paired":
        if not args.robot_ip or not args.pair_file:
            raise SystemExit("Use --robot-ip and --pair-file for an existing owner-approved pairing")
        if args.robot_ip == args.headset_ip or args.robot_ip.is_loopback:
            raise SystemExit("Provide Beni's own private LAN address")
        return PreviewLink.paired(str(args.robot_ip), Path(args.pair_file).expanduser(),
                                  request_video=args.request_video)
    if args.link in ("gateway", "capture"):
        try:
            if args.link == "gateway":
                return PreviewLink.gateway(args.gateway_port)
            if not args.capture_device:
                raise SystemExit("--link capture requires --capture-device from beni-capture --list")
            return PreviewLink.capture(args.capture_device)
        except ValueError as error:
            raise SystemExit(str(error)) from error
    if args.link == "mock":
        return MockRobotLink(args.clip, fps=args.fps, start_outside_manual=args.mock_start_outside_manual)
    if args.link == "sdk":
        if not args.sdk_credentials:
            raise SystemExit("--link sdk requires --sdk-credentials from an authorized Mondo SDK account")
        try:
            return SDKRobotLink(args.sdk_client, Path(args.sdk_credentials), args.sdk_motion,
                                args.sdk_actions, args.sdk_pan_limit_deg, args.sdk_pan_zero_deg,
                                args.sdk_tilt_scale, verbose=args.verbose,
                                pitch_range_deg=args.sdk_pitch_range_deg,
                                start_pitch_channel=args.sdk_start_pitch_channel,
                                aim_only=args.sdk_aim_only, independent_video=args.sdk_independent_video)
        except ValueError as error:
            raise SystemExit(str(error)) from error
    raise SystemExit(f"Unknown robot link: {args.link}")


async def _advertise(port: int, label="Beni bridge"):
    """Advertise over Bonjour if zeroconf is installed. Returns a closer or None."""
    try:
        from zeroconf import ServiceInfo
        from zeroconf.asyncio import AsyncZeroconf
    except ImportError:
        log.warning("zeroconf not installed: no Bonjour advert. Enter this Mac's IP in the app.")
        return None
    host = socket.gethostname().split(".")[0]
    addrs = set()
    with contextlib.suppress(OSError):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))  # no packet is sent; this only picks the outbound interface
            addrs.add(s.getsockname()[0])
    info = ServiceInfo(SERVICE_TYPE, f"{label} on {host}.{SERVICE_TYPE}", port=port,
                       addresses=[socket.inet_aton(a) for a in addrs], server=f"{host}.local.")
    zc = AsyncZeroconf()
    try:
        announcement = await zc.async_register_service(info, allow_name_change=True)
        await announcement
    except BaseException:
        await zc.async_close()
        raise
    log.info("advertising %s on %s:%d", SERVICE_TYPE, ", ".join(addrs) or "?", port)
    return zc.async_close


async def run(link: RobotLink, safety: SafetyController, host: str | None = None,
              port: int = DEFAULT_PORT, advertise: bool = True, headset_ip: str | None = None,
              wait_for_headset_s: float = 0, stats: dict[str, int] | None = None) -> None:
    loop = asyncio.get_running_loop()
    listener = None
    transport = None
    closer = None
    try:
        if not wait_for_headset_s:
            await link.connect()
        endpoint = {"local_addr": (host or "0.0.0.0", port)}
        if host is None and socket.has_dualstack_ipv6():
            # Bonjour may resolve this Mac to either family. One socket keeps one active headset.
            listener = socket.socket(socket.AF_INET6, socket.SOCK_DGRAM)
            listener.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
            listener.bind(("::", port))
            endpoint = {"sock": listener}
        transport, bridge = await loop.create_datagram_endpoint(
            lambda: Bridge(link, safety, headset_ip, stats), **endpoint)
        sock = transport.get_extra_info("socket")
        with contextlib.suppress(OSError):
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
        practice = isinstance(link, DriveSimLink)
        if advertise:
            port = sock.getsockname()[1]
            closer = await _advertise(port, "Beni Drive Practice") if practice else await _advertise(port)
        log.info("bridge listening on udp %s, %s", sock.getsockname()[:2],
                 "practice only" if practice else "motion opt-in" if link.permits_motion() else "video only")
        if wait_for_headset_s:
            # Bind once so the headset can stay connected while video starts.
            # Unrelated traffic and a non-neutral first packet cannot open Beni.
            log.info("Waiting for BecomeBeni on Vision Pro. Camera session has not started.")
            try:
                await asyncio.wait_for(bridge.headset_joined.wait(), wait_for_headset_s)
            except TimeoutError:
                raise RuntimeError("No headset connection. Check both current addresses and whether "
                                   "the network allows devices to communicate. No camera session started.") from None
            await link.connect()
        async with asyncio.TaskGroup() as tg:
            tg.create_task(bridge.stick_loop())
            tg.create_task(bridge.status_loop())
            tg.create_task(bridge.video_loop())
    finally:
        # Last thing we ever tell the robot is "stop".
        with contextlib.suppress(Exception):
            if _control_state(link) in (wire.LINK_READY, wire.LINK_AIM_ONLY):
                link.stop()
        if transport:
            transport.close()
        elif listener is not None:
            listener.close()
        try:
            await link.close()
        finally:
            if closer:
                await closer()


def main(argv: list[str] | None = None) -> None:
    default_clip = Path(__file__).resolve().parents[2] / "fixtures" / "testsrc_640x480_30fps.h265"
    p = argparse.ArgumentParser(description="Bridge between Beni and the BeniFPV headset app")
    p.add_argument("--link", choices=["mock", "drive-sim", "capture", "gateway", "paired", "sdk"], default="mock")
    p.add_argument("--request-video", action="store_true",
                   help="ask a paired Beni for a temporary live stream and keyframes")
    p.add_argument("--robot-ip", type=private_ipv4, help="Beni's known private LAN address, for paired preview")
    p.add_argument("--pair-file", help="owner-provisioned Beni is Alive pairing file outside the checkout")
    p.add_argument("--capture-device", help="explicit Mac capture device ID from beni-capture --list")
    p.add_argument("--gateway-port", type=int, default=8770, help="existing Beni is Alive loopback video relay port")
    p.add_argument("--headset-ip", type=private_ipv4, help="accept control and return video to this private IPv4 address only")
    p.add_argument("--check-preview", action="store_true", help="decode 30 frames locally and quit without opening a server")
    p.add_argument("--sdk-client", default="beni-fpv-sdk", help="path to the compiled SDK helper")
    p.add_argument("--sdk-credentials", help="path to locally exported authorized Mondo credentials")
    p.add_argument("--sdk-independent-video", action="store_true",
                   help="re-encode SDK video on the Mac as independent 512×384 pictures at up to 24 fps")
    movement = p.add_mutually_exclusive_group()
    movement.add_argument("--sdk-motion", action="store_true", help="allow wheel and gimbal commands (default: preview only)")
    movement.add_argument("--sdk-aim-only", action="store_true", help="allow calibrated camera aim with zero drive axes")
    p.add_argument("--sdk-actions", action="store_true", help="allow stunts with SDK telemetry interlocks")
    p.add_argument("--sdk-pan-limit-deg", type=float, default=0, help="measured signed encoder travel for positive pan; 0 disables pan")
    p.add_argument("--sdk-pan-zero-deg", type=float, default=0, help="measured pan encoder value at centre")
    p.add_argument("--sdk-tilt-scale", type=float, default=0, help="calibrated fraction of SDK tilt-reference range, -1 to 1")
    p.add_argument("--sdk-pitch-range-deg", type=float, nargs=2, metavar=("AT_0", "AT_62"),
                   help="calibrated legacy pitch reference angles at channel 0 and 62 for a mode handoff")
    p.add_argument("--sdk-start-pitch-channel", type=int, metavar="CHANNEL",
                   help="verified current pitch channel on a stationary robot already in Manual (0 to 62)")
    p.add_argument("--mock-start-outside-manual", action="store_true", help="rehearse entering manual Camera mode")
    p.add_argument("--clip", default=str(default_clip), help="H.265 Annex-B clip for the mock robot")
    p.add_argument("--fps", type=float, default=30.0, help="replay rate for the mock clip")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--speed-cap", type=float, default=0.30, help="throttle cap, 0 to 1")
    p.add_argument("--yaw-cap", type=float, default=0.60, help="yaw cap, 0 to 1")
    p.add_argument("--no-bonjour", action="store_true")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)
    if args.link != "paired" and (args.robot_ip or args.pair_file or args.request_video):
        p.error("Local pairing requires --link paired")
    if args.link != "sdk" and (args.sdk_motion or args.sdk_aim_only or args.sdk_actions
                               or args.sdk_credentials or args.sdk_independent_video):
        p.error("SDK controls and credentials require --link sdk")
    if args.check_preview and (args.sdk_motion or args.sdk_aim_only or args.sdk_actions or args.link in ("mock", "drive-sim")):
        p.error("--check-preview requires a video-only link")
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    safety = SafetyController(SafetyConfig(speed_cap=args.speed_cap, yaw_cap=args.yaw_cap,
                                           ramp_drive=args.link in ("sdk", "drive-sim")))
    link = make_link(args)
    try:
        if args.check_preview:
            asyncio.run(check_preview(link))
        else:
            paired = args.link == "paired"
            asyncio.run(run(link, safety, port=args.port, advertise=not args.no_bonjour and not paired,
                            headset_ip=str(args.headset_ip) if args.headset_ip else None,
                            wait_for_headset_s=120 if paired else 0))
    except KeyboardInterrupt:
        pass
    except TimeoutError as error:
        raise SystemExit("Timed out waiting for usable video") from error
    except (OSError, RuntimeError) as error:
        raise SystemExit(str(error)) from error
    except ExceptionGroup as errors:
        raise SystemExit(f"Bridge stopped: {errors.exceptions[0]}") from errors


if __name__ == "__main__":
    main()
