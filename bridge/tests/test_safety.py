import pytest

from benibridge import wire
from benibridge.safety import SafetyConfig, SafetyController

D = wire.FLAG_DEADMAN
A = wire.FLAG_ARMED


def ctl(seq, **kw):
    return wire.Control(seq=seq, t_send_us=seq * 20000, **kw)


def settled():
    s = SafetyController()
    for seq in range(31):
        s.on_control(ctl(seq), seq / 50, True)
        s.output(seq / 50)
    return s


def test_idle_before_any_packet():
    s = SafetyController()
    out = s.output(0)
    assert (out.throttle, out.yaw) == (0, 0)
    assert s.state == wire.SAFETY_IDLE


def test_speed_and_yaw_caps_scale_output():
    s = SafetyController()
    s.on_control(ctl(0), 0, True)
    s.on_control(ctl(1, flags=D, throttle=1000, yaw=-1000, head_pan=400, head_tilt=-200), .02, True)
    out = s.output(.02)
    assert (out.throttle, out.yaw, out.head_pan, out.head_tilt) == (300, -600, 400, -200)
    assert s.state == wire.SAFETY_DRIVING


def test_no_motion_without_deadman():
    s = SafetyController()
    s.on_control(ctl(1, throttle=1000, yaw=1000, head_pan=100), 0, True)
    out = s.output(.02)
    assert (out.throttle, out.yaw, out.head_pan) == (0, 0, 100)
    assert s.state == wire.SAFETY_IDLE


def test_stale_and_duplicate_packets_are_dropped():
    s = SafetyController(SafetyConfig(speed_cap=1.0))
    s.on_control(ctl(4), 0, True)
    s.on_control(ctl(5, flags=D, throttle=500), .02, True)
    s.on_control(ctl(4, flags=D, throttle=-900), .10, True)
    s.on_control(ctl(5, flags=D, throttle=-900), .14, True)
    assert s.output(.14).throttle == 500 and s.last_seq == 5
    assert s.output(.18).throttle == 0


def test_watchdog_sends_zero_on_first_expired_tick():
    s = SafetyController()
    s.on_control(ctl(1), 0, True)
    s.on_control(ctl(2, flags=D, throttle=1000, yaw=-800), .02, True)
    assert s.output(.16).throttle == 300
    out = s.output(.18)  # First 50 Hz tick after the 150 ms deadline.
    assert (out.throttle, out.yaw) == (0, 0)
    assert s.state == wire.SAFETY_WATCHDOG


def test_deadman_release_zeros_both_axes_at_next_tick():
    s = settled()
    s.on_control(ctl(31, flags=D, throttle=1000, yaw=1000), .62, True)
    assert s.output(.62).throttle == 300
    s.on_control(ctl(32, throttle=1000, yaw=1000), .64, True)
    out = s.output(.64)
    assert (out.throttle, out.yaw) == (0, 0)


@pytest.mark.parametrize("fault", ["session", "silence", "tick_silence", "lost_link"])
def test_no_resume_from_held_controls_after_fault(fault):
    s = settled()
    s.on_control(ctl(31, flags=D, throttle=1000), .62, True)
    assert s.output(.62).throttle == 300
    if fault == "session":
        s.reset_client()
    elif fault == "tick_silence":
        s.output(.80)
    elif fault == "lost_link":
        s.output(.63, link_ready=False)
    # A valid packet may arrive after a gap before the watchdog loop next runs.
    now = .80 if fault in ("silence", "tick_silence") else .64
    assert s.on_control(ctl(32, flags=D | A, throttle=600, action_id=9,
                            action_code=wire.ACTION_FLIP_BACK), now, True) is None
    assert s.output(now).throttle == 0
    # Releasing L1 with a displaced axis is insufficient.
    s.on_control(ctl(33, yaw=150), now + .02, True)
    s.on_control(ctl(34, flags=D, throttle=500), now + .04, True)
    assert s.output(now + .04).throttle == 0
    s.on_control(ctl(35), now + .06, True)
    s.on_control(ctl(36, flags=D, throttle=500), now + .08, True)
    assert s.output(now + .08).throttle == 150


def test_first_packet_never_triggers_action_or_motion():
    s = SafetyController()
    assert s.on_control(ctl(1, flags=D | A, throttle=800, action_code=wire.ACTION_FLIP_BACK,
                            action_id=77), 0, True) is None
    assert s.last_action_result == wire.RESULT_NONE and s.output(0).throttle == 0


def test_action_requested_once_per_press_after_settling():
    s = settled()
    for i in range(31, 48):
        request = s.on_control(ctl(i, flags=D | A, action_code=wire.ACTION_JUMP, action_id=1),
                               i / 50, True)
        assert request == (wire.ACTION_JUMP if i == 31 else None)
    assert (s.last_action_id, s.last_action_result) == (1, wire.RESULT_REQUESTED)


@pytest.mark.parametrize("flags,throttle,yaw,link,allowed,expected", [
    (D, 0, 0, True, True, wire.RESULT_REFUSED_NOT_ARMED),
    (A, 0, 0, True, True, wire.RESULT_REFUSED_DEADMAN),
    (D | A, 1, 0, True, True, wire.RESULT_REFUSED_SPEED),
    (D | A, 0, -1000, True, True, wire.RESULT_REFUSED_SPEED),
    (D | A, 0, 0, False, True, wire.RESULT_REFUSED_LINK),
    (D | A, 0, 0, True, False, wire.RESULT_REFUSED_LINK),
])
def test_action_refusals(flags, throttle, yaw, link, allowed, expected):
    s = settled()
    got = s.on_control(ctl(31, flags=flags, throttle=throttle, yaw=yaw,
                           action_code=wire.ACTION_FLIP_FORWARD, action_id=1), .62,
                       link, action_allowed=allowed)
    assert got is None and s.last_action_result == expected


def test_stunt_waits_after_actual_output_returns_to_zero():
    s = settled()
    s.on_control(ctl(31, flags=D, throttle=1000, yaw=1000), .62, True)
    assert s.output(.62).yaw == 600
    s.on_control(ctl(32), .64, True)
    assert s.on_control(ctl(33, flags=D | A, action_id=1, action_code=wire.ACTION_FLIP_LEFT),
                        .66, True) is None
    assert s.last_action_result == wire.RESULT_REFUSED_SPEED
    assert s.output(.66).yaw == 0
    for i in range(34, 58):
        s.on_control(ctl(i, action_id=1), i / 50, True)
        s.output(i / 50)
    assert s.on_control(ctl(58, flags=D | A, action_id=2, action_code=wire.ACTION_JUMP),
                        1.16, True) is None
    assert s.last_action_result == wire.RESULT_REFUSED_SPEED
    assert s.on_control(ctl(60, flags=D | A, action_id=3, action_code=wire.ACTION_JUMP),
                        1.20, True) == wire.ACTION_JUMP


def test_action_lockout():
    s = settled()
    assert s.on_control(ctl(31, flags=D | A, action_code=2, action_id=1), .62, True) == 2
    for i in range(32, 180):
        s.on_control(ctl(i, action_id=1), i / 50, True)
    assert s.on_control(ctl(180, flags=D | A, action_code=1, action_id=2), 3.60, True) is None
    assert s.last_action_result == wire.RESULT_REFUSED_LOCKOUT
    assert s.on_control(ctl(182, flags=D | A, action_code=1, action_id=3), 3.64, True) == 1


def test_unknown_action_code_ignored():
    s = settled()
    assert s.on_control(ctl(31, flags=D | A, action_code=99, action_id=1), .62, True) is None


def test_caps_are_clamped():
    assert SafetyConfig(speed_cap=7).speed_cap == 1.0
    assert SafetyConfig(speed_cap=-1).speed_cap == 0.0
