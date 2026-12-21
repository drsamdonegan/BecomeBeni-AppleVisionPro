"""Real HEVC through the same relay, camera subprocess and UDP path as Pilot."""
import asyncio
import contextlib
from fractions import Fraction
import io
from http.server import BaseHTTPRequestHandler, HTTPServer
import socket
import sys
import threading
import time

import pytest

from benibridge import h265, wire
from benibridge.gateway import relay
from benibridge.robot_link.preview import MAX_FRAME, PreviewLink, check_preview
from benibridge.safety import SafetyController
from benibridge.server import main, run


def _mpeg_ts(clip):
    av = pytest.importorskip("av")
    stream = io.BytesIO()
    with av.open(clip, format="hevc") as source, av.open(stream, mode="w", format="mpegts") as target:
        video = target.add_stream_from_template(source.streams.video[0])
        for i, packet in enumerate(source.demux(video=0)):
            if packet.size:
                packet.time_base = Fraction(1, 30)
                packet.dts = packet.pts = i
                packet.duration = 1
                packet.stream = video
                target.mux(packet)
    return stream.getvalue()


@contextlib.contextmanager
def _local_relay(body, status=200, mime="video/mp2t"):
    requests = []

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            requests.append((self.path, self.headers.get("Authorization"), self.headers.get("Cookie")))
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            if status == 302:
                self.send_header("Location", "/not-video")
            self.end_headers()
            with contextlib.suppress(ConnectionError):
                self.wfile.write(body)

        def log_message(self, *args):
            pass

    with HTTPServer(("127.0.0.1", 0), Handler) as server:
        thread = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        thread.start()
        try:
            yield server.server_port, requests
        finally:
            server.shutdown()
            thread.join(timeout=2)


def test_local_relay_and_cli_decode_without_listening(clip, capsys, monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("a local decode must not launch a UDP server")
    monkeypatch.setattr("benibridge.server.run", forbidden)
    with _local_relay(_mpeg_ts(clip)) as (port, requests):
        main(["--link", "gateway", "--gateway-port", str(port), "--check-preview"])
    assert "Decoded 30 frames at 640x480" in capsys.readouterr().out
    assert requests == [("/api/video.ts", None, None)]


@pytest.mark.parametrize(("status", "mime"), [(302, "video/mp2t"), (401, "video/mp2t"), (200, "text/html")])
def test_gateway_never_follows_redirect_or_accepts_login_page(status, mime):
    pytest.importorskip("av")
    with _local_relay(b"invalid", status=status, mime=mime) as (port, requests):
        with pytest.raises(RuntimeError, match="MPEG-TS"):
            relay(port, io.BytesIO())
        assert requests == [("/api/video.ts", None, None)]


@pytest.mark.parametrize("data", [b"bad!", b"\0" * 4, (MAX_FRAME+1).to_bytes(4, "big"),
                                  b"\0\0\0\x03bad", b"\0\0\0\x03b"])
def test_camera_rejects_bad_stream_and_reaps_child(data):
    link = PreviewLink([sys.executable, "-c", f"import sys; sys.stdout.buffer.write({data!r})"])

    async def exercise():
        await link.connect()
        try:
            with pytest.raises(RuntimeError):
                await anext(link.video_frames())
        finally:
            await link.close()
            await link.close()
        assert link.state() == wire.LINK_DISCONNECTED

    asyncio.run(exercise())


def test_camera_producer_udp_reassembled_video_has_no_controller(clip, tmp_path):
    av = pytest.importorskip("av")
    encoded = tmp_path / "framed.bin"
    pictures = [au for au, _ in h265.access_units(h265.split_nals(clip.read_bytes()))]
    with encoded.open("wb") as f:
        for au in [pictures[1], *pictures]:   # Skip an undecodable leading delta frame.
            f.write(len(au).to_bytes(4, "big") + au)
    producer = """
import sys, time
assert not sys.stdin.buffer.read()
with open(sys.argv[1], 'rb') as source:
    while header := source.read(4):
        sys.stdout.buffer.write(header + source.read(int.from_bytes(header, 'big')))
        sys.stdout.buffer.flush()
        time.sleep(0.02)
time.sleep(8)
"""
    link = PreviewLink([sys.executable, "-c", producer, str(encoded)])
    assert not link.permits_motion()
    with pytest.raises(RuntimeError):
        link.send_sticks(0, 0, 0, 0)
    with pytest.raises(RuntimeError):
        link.send_action(1)

    async def test_io():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
            reserve.bind(("127.0.0.1", 0))
            port = reserve.getsockname()[1]
        loop = asyncio.get_running_loop()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        sock.setblocking(False)
        task = asyncio.create_task(run(link, SafetyController(), host="127.0.0.1", port=port,
                                       advertise=False, headset_ip="127.0.0.1", wait_for_headset_s=3))
        reassembler = wire.Reassembler()
        decoder = av.CodecContext.create("hevc", "r")
        decoder.thread_count = 1
        pictures_rx = 0
        preview = False

        # The headset sends a heartbeat independently of incoming pictures.
        # Cancelling sock_recv at each tick can discard a datagram that's
        # already been read from the socket, including part of a keyframe.
        async def heartbeat():
            for seq in range(1, 501):
                control = wire.Control(seq, time.monotonic_ns() // 1000, flags=wire.FLAG_REQUEST_KEYFRAME)
                sock.sendto(control.encode(), ("127.0.0.1", port))
                await asyncio.sleep(0.02)

        sender = asyncio.create_task(heartbeat())
        try:
            async with asyncio.timeout(6):
                while not preview or pictures_rx < 10:
                    datagram = await loop.sock_recv(sock, 2048)
                    if wire.packet_type(datagram) == wire.TYPE_STATUS:
                        status = wire.Status.decode(datagram)
                        assert status.speed_cap_pct == 0
                        assert status.link_state != wire.LINK_READY
                        preview |= status.link_state == wire.LINK_PREVIEW
                    else:
                        item = reassembler.push(wire.VideoFragment.decode(datagram))
                        if item:
                            pictures_rx += len(decoder.decode(av.Packet(item[0])))
        except TimeoutError:
            pytest.fail(f"preview={preview} decoded={pictures_rx} dropped={reassembler.dropped}")
        finally:
            sender.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await sender
            sock.close()
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task
            assert link.state() == wire.LINK_DISCONNECTED
    asyncio.run(test_io())


@pytest.mark.parametrize("peer,flags", [("127.0.0.2", 0), ("127.0.0.1", wire.FLAG_ARMED)])
def test_unrelated_or_armed_headset_cannot_start_camera(peer, flags, monkeypatch):
    async def test_io():
        link = PreviewLink([])
        monkeypatch.setattr(link, "connect", lambda: pytest.fail("unexpected camera session"))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
            reserve.bind(("127.0.0.1", 0))
            port = reserve.getsockname()[1]
        task = asyncio.create_task(run(link, SafetyController(), host="127.0.0.1", port=port,
                                       advertise=False, headset_ip=peer, wait_for_headset_s=0.15))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for seq in range(1, 5):
                await asyncio.sleep(0.02)
                sock.sendto(wire.Control(seq, time.monotonic_ns() // 1000, flags=flags).encode(),
                            ("127.0.0.1", port))
            with pytest.raises(RuntimeError, match="No headset connection"):
                await task
        assert link.state() == wire.LINK_DISCONNECTED
    asyncio.run(test_io())


def test_separate_headers_are_joined_before_video_reaches_headset(clip, tmp_path):
    key, _ = next(h265.access_units(h265.split_nals(clip.read_bytes())))
    nals = h265.split_nals(key)
    units = [b"\0\0\0\1" + n for n in nals if h265.nal_type(n) in h265.PARAMETER_SET_TYPES]
    units.append(b"".join(b"\0\0\0\1" + n for n in nals if h265.is_vcl(h265.nal_type(n))))
    source = tmp_path / "framed"
    source.write_bytes(b"".join(len(p).to_bytes(4, "big") + p for p in units))

    async def read():
        link = PreviewLink([sys.executable, "-c",
                            "import sys;sys.stdout.buffer.write(open(sys.argv[1],'rb').read())", str(source)])
        await link.connect()
        try:
            frame = await anext(link.video_frames())
            assert frame.keyframe and h265.is_keyframe(frame.data)
        finally:
            await link.close()

    asyncio.run(read())


@pytest.mark.parametrize("args", [
    ["--link", "gateway", "--check-preview", "--sdk-motion"],
    ["--link", "capture", "--check-preview", "--sdk-aim-only"],
    ["--link", "sdk", "--sdk-actions", "--check-preview"],
    ["--check-preview"], ["--link", "gateway", "--check-preview", "--gateway-port", "0"],
    ["--link", "sdk", "--sdk-motion", "--sdk-aim-only"],
])
def test_disallow_mixed_permissions(args):
    with pytest.raises(SystemExit):
        main(args)
