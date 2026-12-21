"""Optional camera timing. Only the existing connected owner socket is read."""
from __future__ import annotations

import io
from queue import Queue, Empty, Full
import socket
import struct
import sys
from threading import Event, Thread
import time

from .feedback import BATCH, MODE, ROBOT


class ArrivalClock:
    """Read kernel arrival times on macOS when available, else record only user time."""

    def __init__(self, sock):
        self.scale = None
        if sys.platform == "darwin":
            # Darwin sys/socket.h SO_TIMESTAMP_MONOTONIC and SCM_TIMESTAMP_MONOTONIC.
            # These options are not exported by all Python builds.
            import ctypes
            try:
                base = (ctypes.c_uint32 * 2)()
                if ctypes.CDLL(None).mach_timebase_info(ctypes.byref(base)) == 0 and all(base):
                    sock.setsockopt(socket.SOL_SOCKET, 0x0800, 1)
                    self.scale = tuple(base)
            except (OSError, AttributeError):
                pass

    def receive(self, sock):
        if self.scale is None:
            return sock.recv(65535), None, time.monotonic_ns()
        data, arrived, read, _ = self.receive_from(sock)
        return data, arrived, read

    def receive_from(self, sock):
        if self.scale is None:
            data, peer = sock.recvfrom(65535)
            return data, None, time.monotonic_ns(), peer
        data, aux, flags, peer = sock.recvmsg(65535, socket.CMSG_SPACE(8))
        read = time.monotonic_ns()
        arrived = None
        for level, kind, value in aux:
            if (level == socket.SOL_SOCKET and kind == 0x04 and len(value) == 8
                    and not flags & socket.MSG_CTRUNC):
                raw, = struct.unpack("=Q", value)
                tick = raw*self.scale[0]//self.scale[1]
                # An unknown clock must never be attributed to a network gap.
                if 0 <= read-tick <= 5_000_000_000:
                    arrived = tick
        return data, arrived, read, peer


class ReceiveTiming:
    """Aggregate numeric timing between consecutive complete pictures.

    Packet counts include status and keepalives on this same session. A
    transport release can deliver multiple pictures on one packet.
    """

    def __init__(self):
        self.previous = None
        self.last_picture = 0
        self.last_hold = 0
        self.rows = []
        self.reset()

    def reset(self):
        self.count = self.stamped = 0
        self.gap = self.kernel_gap = self.lag = self.dispatch = 0
        self.peak = self.last_hold
        self.known = True

    def packet(self, arrived, read, done, pictures, held):
        self.count += 1
        self.dispatch = max(self.dispatch, done-read)
        self.peak = max(self.peak, held)
        self.last_hold = held
        if arrived is not None:
            self.stamped += 1
            self.lag = max(self.lag, read-arrived)
        if self.previous is not None:
            prior, last_read = self.previous
            self.gap = max(self.gap, read-last_read)
            if prior is None or arrived is None or arrived < prior:
                self.known = False
            else:
                self.kernel_gap = max(self.kernel_gap, arrived-prior)
        self.previous = arrived, read
        if pictures > self.last_picture:
            complete = self.known and self.count == self.stamped and self.last_picture > 0
            self.rows.append([self.last_picture+1, pictures, self.count, self.stamped,
                              round(self.gap/1000), round(self.kernel_gap/1000) if complete else None,
                              round(self.lag/1000) if self.stamped else None,
                              round(self.dispatch/1000), self.peak])
            self.last_picture = pictures
            self.reset()

    def report(self):
        return dict(columns=["first_unit", "last_unit", "packets", "timestamped",
                             "max_read_gap_us", "max_kernel_gap_us", "max_socket_wait_us",
                             "max_dispatch_us", "peak_held_segments"], releases=self.rows)


class DecodeQueue(io.BytesIO):
    """Drain the authenticated connection without waiting on the HEVC process.

    One FIFO carries compressed pictures and status. Never drop a compressed
    dependency or reorder status. Only decoded pictures may be superseded.
    """

    def __init__(self, sink, live):
        super().__init__()
        self.sink, self.live = sink, live
        self.queue = Queue(maxsize=32)
        self.closing = Event()
        self.wait_us = {}
        self.high_water = 0
        self.thread = Thread(target=self.process, name="beni-camera-decode", daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *args):
        self.closing.set()
        self.thread.join(timeout=2.5)
        if self.thread.is_alive():
            self.live.failure = "Camera decode queue timed out"
        self.close()

    def submit(self, topic, data, stamp):
        if self.live.stopped() or self.closing.is_set():
            return
        try:
            self.queue.put_nowait((topic, data, stamp))
            self.high_water = max(self.high_water, self.queue.qsize())
        except Full:
            self.live.failure = "Camera decode backlog"

    def observe(self, topic, payload, stamp):
        if topic in (ROBOT, MODE, BATCH):
            self.submit(topic, payload, stamp)

    def flush(self):
        packet = self.getvalue()
        self.seek(0)
        self.truncate()
        if packet:
            self.submit(None, packet, time.monotonic())

    def process(self):
        try:
            while not self.live.stopped():
                try:
                    topic, data, stamp = self.queue.get(timeout=.025)
                except Empty:
                    if self.closing.is_set() and self.queue.empty():
                        return
                    continue
                if topic is None:
                    self.wait_us[self.sink.input_index+1] = round((time.monotonic()-stamp)*1e6)
                    self.sink.decode(data, stamp)
                else:
                    self.live.observe(topic, data, stamp)
        except Exception as exc:
            self.live.failure = "Camera queue failed. " + type(exc).__name__
