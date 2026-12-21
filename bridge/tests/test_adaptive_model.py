"""Deterministic input timing. No paired sessions or devices."""
import shutil

import pytest

from benibridge.adaptive_model import Pair, build_library, sustained_turns
from benibridge.check_adaptive import stale_intervals


@pytest.fixture(scope="module")
def library():
    if not shutil.which("swiftc"):
        pytest.skip("Swift compiler unavailable")
    return build_library()


@pytest.fixture
def pair(library):
    model = Pair(library)
    try:
        model.start(10., 9.998, 9.999, 0)
        yield model
    finally:
        model.close()


def test_observation_enters_only_on_arrival(pair):
    pair.pose(10.012, 10.041, 6)
    pair.advance(10.046)
    assert [row[0] for row in pair.rows] == [0]*9 + [6]
    # 95 ms of virtual command delay beginning at the first available tick.
    for i in range(1, 10):
        t = 10.041 + .012*i
        pair.pose(t-.005, t, 6)
    assert all(r[1] == r[3] == 0 for r in pair.rows[:28])
    assert pair.rows[28][1] > 0 and pair.rows[28][3] > 0


def test_expiry_between_ticks_stays_latched_after_fresh_input(pair):
    # Previous issue was -2 ms, so the deadline falls between 140 and 145.
    pair.pose(10.138, 10.144, 6)
    for i in range(1, 16):
        t = 10.144 + .012*i
        pair.pose(t-.005, t, 6)
    assert pair.stopped_ms == 143
    assert len(pair.rows) == 29
    assert tuple(pair.output) == (0, 0, 0, 0)
    assert pair.summary()["steps"] == 29 and not pair.rows


def test_short_hold_waits_for_two_new_samples(pair):
    pair.pose(10.092, 10.099, 2)
    pair.advance(10.111)
    assert pair.held_ms == 115
    assert pair.rows[16][0] is None
    pair.pose(10.106, 10.112, 2)
    pair.advance(10.121)
    assert pair.held_ms == 115 and pair.stopped_ms is None


def test_stop_and_destroy_are_final(pair):
    with pytest.raises(ValueError):
        pair.pose(9.999, 10.001, float("nan"))
    with pytest.raises(ValueError):
        pair.advance(9.99)
    pair.close()
    pair.close()
    with pytest.raises(ValueError):
        pair.advance(11.0)


def test_stale_windows_cover_already_late_replies_and_trailing_silence():
    samples = [(19.99, 20., False), (20.03, 20.12, False), (20.124, 20.13, False)]
    assert stale_intervals(samples, 20., 20.25) == [
        [-10., 65., 120.], [30., 120., 130.], [124., 199., 250.]]


def test_stale_or_tiny_movements_do_not_count_as_turns():
    rows = [(yaw,) for yaw in [0]*10 + [6]*10 + [None] + [6]*15 + [0]*10 + [-3.1]*120]
    assert sustained_turns(rows) == []


def test_comparison_command_cannot_be_selected_with_a_motor_keyword(monkeypatch, tmp_path):
    from benibridge import check_adaptive as live, check_pan_link as link
    monkeypatch.setattr(link, "load_key", lambda: b"k"*32)
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: pytest.fail("route check"))
    monkeypatch.setattr(live, "build_library", lambda: object())
    for word in ("TURNS", "TRACK", "HEADNOD", ""):
        monkeypatch.setattr("builtins.input", lambda _: word)
        live.run(tmp_path)
    assert not list(tmp_path.iterdir())


def test_standing_controller_prompt_blocks_camera(monkeypatch):
    from benibridge import check_adaptive as live, check_camera_handoff as handoff
    monkeypatch.setattr(handoff, "standing_nod_open", lambda: True)
    monkeypatch.setattr("builtins.input", lambda _: "")
    monkeypatch.setattr(live, "camera_view", lambda _: pytest.fail("camera opened"))
    with pytest.raises(live.Stop, match="Standing"):
        live.stable_view("192.168.7.19")

def test_fresh_hold_after_silence_confirms_direction_without_inventing_delay(pair):
    wave = [0]*30 + [2]*6 + [None]*9 + [6]*55 + [None]*8 + [6]*35
    wave += [0]*40 + [None]*8 + [-6]*55
    pair.rows = [(angle, 0., 0., 0., 0.) for angle in wave]
    result = pair.summary()
    assert result["right_turns"] == result["left_turns"] == 1
    assert result["direct"]["median_crossing_ms"] is None
    assert result["adaptive"]["median_crossing_ms"] is None


def test_gap_during_ramp_keeps_centre_for_a_later_observed_crossing():
    wave = [0]*10 + [2]*10 + [None]*8 + [2.5]*10 + [3.2]*10 + [5]*30
    assert sustained_turns([(x,) for x in wave]) == [(38, 1)]


def test_motion_lag_compares_known_delays_on_same_samples():
    import math
    from benibridge.adaptive_model import motion_lag
    def ramp(i):
        return 7 * math.sin(i*.012)
    rows = [(None if 178 <= i < 198 else ramp(i), ramp(i-32), 0, ramp(i-23), 0)
            for i in range(1200)]
    fit, span = motion_lag(rows)
    assert fit == {1: 160, 3: 115} and span > 500
    assert motion_lag([(0,0,0,0,0)]*800) == ({}, 0)
    assert not motion_lag([(i/20,0,0,0,0) for i in range(500)])[0]
    assert not motion_lag([(r[0],0,0,r[3],0) for r in rows])[0]
    assert not motion_lag([(r[0],r[0] or 0,0,r[3],0) for r in rows])[0]


def test_free_look_accepts_sudden_full_reversals_only_in_virtual_mode(library, pair):
    with pytest.raises(ValueError):
        pair.pose(10.01, 10.012, 40)
    wide = Pair(library, free_look=True)
    try:
        wide.start(10., 9.998, 9.999, 0)
        with pytest.raises(ValueError):
            wide.pose(10.01, 10.012, 40.1)
        for i in range(1, 1501):
            target = (40., -40., 0.)[i//160 % 3]
            wide.pose(10.+i*.01-.002, 10.+i*.01, target)
        assert wide.stopped_ms is None and len(wide.rows) == 3000
        for col in (1, 3):
            assert all(abs(row[col]) <= 40 and abs(row[col+1]) <= 75.001 for row in wide.rows)
            assert min(row[col] for row in wide.rows) < -38 and max(row[col] for row in wide.rows) > 38
    finally:
        wide.close()
