"""Test vectors for the headset's own Beni link (apple/BeniCore BeniLink), from the pinned Python.

Driving without the Mac, stage 1. The Swift link must behave exactly like the pinned
community transport the Mac uses (paired_runtime), so this runs that transport's AppCore against
its own FakeBeni with the clock and every random draw made deterministic, and records:

  crypto    key derivation and sealed records for fixed keys and nonces
  sessions  every datagram Beni sent to the app (with its time), every app tick, scripted requests
            and heartbeats, and every datagram the app sent back, byte for byte; plus the plaintext
            business messages and media segments the app delivered

The Swift tests replay the same inputs, with the same random bytes, and must send the same bytes.
Beni's side here is FakeBeni (the transport's own stand-in): this proves parity with the Mac's
Python, not with Beni itself, which only a live session can.

    python tools/beni_link_vectors.py > ../apple/BeniCore/Tests/BeniCoreTests/BeniLinkVectors.swift
"""
from __future__ import annotations

import json
import os
import random
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from benibridge import paired_runtime  # noqa: E402

core, media = paired_runtime.load()
ss = sys.modules["beni.secure_session"]

from cryptography.hazmat.primitives import serialization  # noqa: E402
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey  # noqa: E402

CLOCK = [0.0]
REAL_URANDOM = os.urandom


def raw_pub(k):
    return k.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)


def protobuf(path, **fields):
    from nebi.catalog.registry import CATALOG
    message = CATALOG.get_proto_class(path)()
    message.header.seq_num = fields.pop("seq", 1)
    for k, v in fields.items():
        setattr(message.data, k, v)
    return message.SerializeToString()


class Draws:
    """os.urandom, deterministic, with every draw made on the app's behalf recorded in order."""

    def __init__(self, seed):
        self.app = random.Random(seed)
        self.other = random.Random(seed + 1000)
        self.app_draws = []

    def __call__(self, n):
        frame = sys._getframe(1)
        for_app = False
        while frame is not None:
            me = frame.f_locals.get("self")
            if isinstance(me, core.AppCore):
                for_app = True
                break
            if isinstance(me, core.FakeBeni):
                break
            frame = frame.f_back
        rng = self.app if for_app else self.other
        data = bytes(rng.getrandbits(8) for _ in range(n))
        if for_app:
            self.app_draws.append(data.hex())
        return data


def crypto_vectors():
    rng = random.Random(7)
    b = lambda n: bytes(rng.getrandbits(8) for _ in range(n))  # noqa: E731
    app = X25519PrivateKey.from_private_bytes(b(32))
    dev = X25519PrivateKey.from_private_bytes(b(32))
    pair_id, req_id = b(16), 0x1234ABCD
    app_nonce, dev_nonce, sid = b(32), b(32), b(8)
    k0, k1, th = ss.derive(ss.CH_ZENOH, app, pair_id, req_id, raw_pub(app), raw_pub(dev), app_nonce,
                           dev_nonce, sid, raw_pub(dev))
    k0d, k1d, thd = ss.derive(ss.CH_ZENOH, dev, pair_id, req_id, raw_pub(app), raw_pub(dev), app_nonce,
                              dev_nonce, sid, raw_pub(app))
    assert (k0, k1, th) == (k0d, k1d, thd)
    app_chan = ss.SecureChannel(ss.CH_ZENOH, 0, pair_id, req_id, sid, th, k0, k1)
    dev_chan = ss.SecureChannel(ss.CH_ZENOH, 1, pair_id, req_id, sid, th, k0, k1)
    seals = []
    for role, chan, topic in ((0, app_chan, "app/cmd/vt/status_req"), (1, dev_chan, "device/status/robot/status"),
                              (0, app_chan, "app/security/session"), (1, dev_chan, "device/cmd/vt/status_rsp")):
        for _ in range(2):
            plain = b(rng.randrange(1, 60))
            rec = chan.seal(plain, topic=core.aad_suffix(topic))
            seals.append(dict(role=role, topic=topic, plain=plain.hex(), record=rec.hex()))
    return dict(app_priv=app.private_bytes_raw().hex(), dev_priv=dev.private_bytes_raw().hex(),
                app_pub=raw_pub(app).hex(), dev_pub=raw_pub(dev).hex(), pair_id=pair_id.hex(),
                req_id=req_id, app_nonce=app_nonce.hex(), dev_nonce=dev_nonce.hex(), sid=sid.hex(),
                k_app=k0.hex(), k_dev=k1.hex(), th=th.hex(), seals=seals,
                ctl_hello=ss.ctl_encode(ss.T_HELLO_APP, pair_id, req_id, app_nonce).hex(),
                env_ctl=core.env_ctl(b"\x01\x02\x03").hex(), env_sealed=core.env_sealed(b"\x09" * 40).hex(),
                aad_suffix=core.aad_suffix("app/security/session").hex(),
                z_init=core.z_init(b"\x11" * 16, core.WAI_CLIENT, batch=1457).hex(),
                z_open=core.z_open(10000, 0x0ABCDEF, cookie=b"cookie!").hex(),
                n_put=core.n_put("app/cmd/vt/status_req", b"\x05" * 7).hex(),
                n_declare=core.n_declare_subscriber(1, "device/**").hex(),
                mz_open=core.mz_ctl(core.MZ_OPEN, 1).hex(), mz_data=core.mz_data(1, b"\x04\x05").hex(),
                heartbeat_neutral=media.RcHeartbeat(nav_flag=1).pack().hex())


def media_write(ucp, body, flags):
    sn = ucp.snd_nxt
    ucp.snd_nxt = (sn + 1) & 0xFFFF
    ucp.send(core.ucp_segment(body, flags=flags, sn=sn, una=ucp.rcv_nxt))


def session(name, seed, loss, steps, script):
    draws = Draws(seed)
    os.urandom = draws
    core.time.monotonic = lambda: CLOCK[0]
    CLOCK[0] = 0.0
    lossy = random.Random(seed + 7)
    try:
        app_id = X25519PrivateKey.from_private_bytes(bytes(range(1, 33)))
        dev_id = X25519PrivateKey.from_private_bytes(bytes(range(101, 133)))
        pair_id = bytes(range(200, 216))
        events, sent, to_app, to_dev = [], [], [], []
        plain, mediad = [], []

        def app_send(d):
            sent.append([round(CLOCK[0], 6), d.hex()])
            if lossy.random() >= loss:
                to_dev.append(d)

        def dev_send(d):
            if lossy.random() >= loss:
                to_app.append(d)

        app = core.AppCore(app_send, app_id, pair_id, raw_pub(dev_id), log=lambda s: None)
        dev = core.FakeBeni(dev_send, dev_id, raw_pub(app_id), pair_id)
        app.on_plain = lambda topic, p: plain.append([topic, p.hex()])
        app.ucp.on_media = lambda sub, body, flags: mediad.append([sub, flags, body.hex()])
        events.append(["start", 0.0])
        app.start()
        ready_at = None
        for step in range(steps):
            CLOCK[0] = t = round(step * 0.01, 6)
            while to_app or to_dev:
                while to_app:
                    d = to_app.pop(0)
                    events.append(["rx", t, d.hex()])
                    app.on_dgram(d)
                while to_dev:
                    dev.on_dgram(to_dev.pop(0))
            if app.state == "ready" and ready_at is None:
                ready_at = step
            if ready_at is not None:
                for action in script.get(step - ready_at, []):
                    action(app, dev, events, t)
            events.append(["tick", t])
            app.tick()
            dev.ucp.tick()
        return dict(name=name, loss=loss, app_priv=app_id.private_bytes_raw().hex(), pair_id=pair_id.hex(),
                    device_pub=raw_pub(dev_id).hex(), app_random=draws.app_draws, events=events, sent=sent,
                    plain=plain, media=mediad, final_state=app.state, ready_step=ready_at,
                    responses={str(k): v[0] for k, v in app.responses.items()})
    finally:
        os.urandom = REAL_URANDOM


def request(path, data, topic=None):
    def act(app, dev, events, t):
        events.append(["request", t, path, data.hex(), topic or ""])
        seq = app.request(path, data, topic=topic)
        if path == "/cmd/vt/status":      # FakeBeni knows only Wi-Fi requests: answer like Beni
            rt = "device/cmd/vt/status_rsp"
            body = core.wrap_req(seq, bytes.fromhex("0802100f18b80d"))   # ready 1, 15 fps, 1720 kbps
            dev._put(rt, core.env_sealed(dev.chan.seal(body, topic=core.aad_suffix(rt))))
    return act


def heartbeat(word):
    def act(app, dev, events, t):
        events.append(["heartbeat", t, word.hex()])
        app.ucp.hb_payload = lambda: word
        try:
            app.ucp.ack()
        finally:
            app.ucp.hb_payload = None
    return act


def status():
    def act(app, dev, events, t):
        for topic, payload in (
                ("device/status/robot/status", protobuf("/status/robot/status", seq=5, robot_state=3, velocity=-12,
                                                        pitch_angle=15, gimbal_angle=-337, roll_angle=-3,
                                                        height=111, sport_mode=2, abnormal_flags=0,
                                                        trip_odom_dis=2.5, obstacle_dis=65535)),
                ("device/status/scheduler/status", protobuf("/status/scheduler/status", seq=6, current_mode=2,
                                                            sub_mode=1, is_locked=0, is_paused=0, ego_active=1,
                                                            obstacle_avoidance_flags=11)),
                ("device/status/pmu/osd_status", protobuf("/status/pmu/osd_status", seq=7, soc=80, power_bits=1,
                                                          abnormal_flags=0))):
            dev._put(topic, core.env_sealed(dev.chan.seal(payload, topic=core.aad_suffix(topic))))
    return act


def video():
    def act(app, dev, events, t):
        key = b"\x00\x00\x00\x01\x40\x01" + bytes(1500) + b"\x00\x00\x00\x01\x26\x01" + bytes(1300)
        for i in range(0, len(key), 1000):
            last = i + 1000 >= len(key)
            media_write(dev.ucp, key[i:i + 1000], media.FLAGS_VIDEO_LAST if last else media.FLAGS_VIDEO_MID)
        media_write(dev.ucp, b"\x00\x00\x00\x01\x02\x01" + bytes(300), media.FLAGS_VIDEO_LAST)
    return act


def main():
    neutral = media.RcHeartbeat(nav_flag=1).pack()
    script = {0: [status()], 3: [request("/cmd/vt/status", bytes.fromhex("08011203000000"))],
              5: [heartbeat(neutral)], 8: [video()], 12: [request("/cmd/vt/set_mode", b"\x08\x01")],
              20: [status(), heartbeat(neutral)],
              30: [request("/cmd/vt/req_iframe", b"\x08\x01", topic="app/cmd/vt/req_iframe")]}
    out = dict(crypto=crypto_vectors(),
               sessions=[session("clean", 11, 0.0, 600, script),
                         session("lossy", 12, 0.12, 900, {0: [status()], 10: [status()]})])
    for s in out["sessions"]:
        assert s["final_state"] == "ready", (s["name"], s["final_state"])
    text = json.dumps(out, separators=(",", ":"))
    print("// Generated by bridge/tools/beni_link_vectors.py from the pinned Python transport. Do not edit.")
    print("let beniLinkVectorsJSON = #\"\"\"")
    for i in range(0, len(text), 160):
        print(text[i:i + 160])
    print("\"\"\"#")


if __name__ == "__main__":
    main()
