import random

import pytest

from benibridge import wire


def test_mode_status_extension_keeps_the_legacy_status_layout():
    old = wire.Status(last_seq=123).encode()
    extended = wire.Status(last_seq=123, camera_mode=wire.CAMERA_SWITCH_PENDING).encode()
    assert extended == old + b"\x03"
    assert wire.Status.decode(old).camera_mode is None
    assert wire.Status.decode(extended).camera_mode == wire.CAMERA_SWITCH_PENDING


def test_sizes_match_spec():
    assert (wire.CONTROL_SIZE, wire.STATUS_SIZE, wire.VIDEO_HEADER_SIZE, wire.FLASH_SIZE) == (28, 42, 22, 12)


def test_control_round_trip():
    c = wire.Control(seq=7, t_send_us=123456789012, flags=wire.FLAG_DEADMAN | wire.FLAG_ARMED,
                     action_code=wire.ACTION_FLIP_LEFT, action_id=65535,
                     throttle=-1000, yaw=1000, head_pan=-5, head_tilt=250)
    assert wire.Control.decode(c.encode()) == c


def test_control_known_bytes():
    # Shared with the Swift tests: keep both in step with docs/PROTOCOL.md.
    c = wire.Control(seq=1, t_send_us=2, flags=3, action_code=1, action_id=4,
                     throttle=100, yaw=-100, head_pan=500, head_tilt=-500)
    assert c.encode().hex() == "424601010100000002000000000000000301040064009cfff4010cfe"


def test_control_axes_clamped_on_decode():
    raw = bytearray(wire.Control(1, 0, throttle=1000).encode())
    raw[20:22] = (32000).to_bytes(2, "little", signed=True)
    assert wire.Control.decode(bytes(raw)).throttle == 1000


def test_status_round_trip_and_known_bytes():
    s = wire.Status(last_seq=9, echo_t_send_us=10, bridge_time_us=11, link_state=2, safety_state=1,
                    last_action_id=12, last_action_result=1, speed_cap_pct=30,
                    video_width=1920, video_height=1440, flash_us=13)
    assert wire.Status.decode(s.encode()) == s
    assert s.encode().hex() == ("42460102090000000a000000000000000b00000000000000"
                                "02010c00011e8007a0050d00000000000000")


@pytest.mark.parametrize("bad", [b"", b"\x00\x00\x01\x01", b"\x42\x46\x02\x01" + bytes(24)])
def test_rejects_garbage(bad):
    with pytest.raises(wire.WireError):
        wire.Control.decode(bad)


def test_seq_newer_handles_wrap():
    assert wire.seq_newer(5, 4)
    assert not wire.seq_newer(4, 4)
    assert not wire.seq_newer(3, 4)
    assert wire.seq_newer(2, 0xFFFFFFFE)


def test_fragment_round_trip():
    data = bytes(random.Random(1).randbytes(5000))
    frags = wire.fragment_frame(1, data, True, 99)
    assert len(frags) == 5 and all(len(f.payload) <= 1200 for f in frags)
    r = wire.Reassembler()
    out = None
    for f in frags:
        out = r.push(wire.VideoFragment.decode(f.encode()))
    assert out == (data, True)


def test_reassembly_out_of_order():
    data = bytes(range(256)) * 20
    frags = wire.fragment_frame(1, data, True, 0)
    random.Random(2).shuffle(frags)
    r = wire.Reassembler()
    results = [r.push(f) for f in frags]
    assert results[-1] == (data, True) and all(x is None for x in results[:-1])


def test_reassembler_waits_for_keyframe_after_loss():
    r = wire.Reassembler()
    key = wire.fragment_frame(1, b"K" * 3000, True, 0)
    p2 = wire.fragment_frame(2, b"a" * 3000, False, 0)
    p3 = wire.fragment_frame(3, b"b" * 3000, False, 0)
    key4 = wire.fragment_frame(4, b"L" * 3000, True, 0)
    p5 = wire.fragment_frame(5, b"c" * 100, False, 0)
    got = []
    for f in key + p2[:-1] + p3 + key4 + p5:   # frame 2 loses its last fragment
        out = r.push(f)
        if out:
            got.append(out[0][:1])
    assert got == [b"K", b"L", b"c"]            # 3 is undecodable without 2
    assert r.dropped == 2


def test_reassembler_starts_only_on_keyframe():
    r = wire.Reassembler()
    assert r.push(wire.fragment_frame(10, b"p", False, 0)[0]) is None
    assert r.push(wire.fragment_frame(11, b"k", True, 0)[0]) == (b"k", True)


def test_reassembly_under_five_percent_loss_never_delivers_corrupt_frames():
    rng = random.Random(3)
    r = wire.Reassembler()
    frames = {n: (bytes([n % 256]) * rng.randint(100, 6000), n % 30 == 1) for n in range(1, 301)}
    delivered = 0
    decodable = False
    for n, (data, key) in frames.items():
        for f in wire.fragment_frame(n, data, key, 0):
            if rng.random() < 0.05:
                continue
            out = r.push(f)
            if out:
                assert out == (data, key)          # byte-exact or nothing
                assert key or decodable            # never a delta frame after a gap
                decodable = True
                delivered += 1
        if r.waiting_for_keyframe:
            decodable = False
    assert 30 < delivered < 300


def test_flash_round_trip():
    assert wire.decode_flash(wire.encode_flash(1234567890123)) == 1234567890123
