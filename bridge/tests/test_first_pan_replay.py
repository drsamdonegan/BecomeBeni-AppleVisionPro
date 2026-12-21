"""In-memory timing tests. Only numeric observations enter the model."""
import pytest

pytest.importorskip("nebi")

from benibridge.first_pan_replay import Observation, compare
from benibridge.feedback import ROBOT, MODE, POWER
from test_folded_pan import BODY, MANUAL, POWER_INFO


def synthetic(side=1):
    gaps = [(2.71+.524*i, 2.81+.524*i) for i in range(-4,2)]
    rows, arrivals = [], []
    presented = None
    for i in range(800):
        t = i/200
        gap = any(a < t < b for a,b in gaps)
        if not gap:
            arrivals.append(t)
        reply = (t-.007, 0 if t < 3 else side*60) if i%3 == 0 and not gap else None
        samples = []
        if i%20 == 0 and not gap:
            samples = [(ROBOT, BODY, t), (MODE, dict(MANUAL, manual_state_byte0=0), t), (POWER, POWER_INFO, t)]
        if i%8 == 0 and not gap and not 3.23 <= t < 3.44:
            presented = t-.055
        rows.append(Observation(t, reply, samples, presented, 3, len(arrivals), False, False))
    return rows, arrivals


@pytest.mark.parametrize("side,name", [(-1,"left"), (1,"right")])
def test_late_picture_changes_first_decision_only_after_fresh_input(side, name):
    rows, arrivals = synthetic(side)
    result = compare(rows, arrivals, True)
    current, sequential = result["current"], result["sequential"]
    assert current["side"] == sequential["side"] == name
    assert current["overlap_used"] and not sequential["overlap_used"]
    assert current["first_gesture_ms"] == sequential["first_gesture_ms"]
    assert current["radio_deferrals"] > 0
    assert current["gesture_to_decision_ms"] < sequential["gesture_to_decision_ms"]
    # The previous picture cannot satisfy either controller.
    prefix = compare(rows[:688], arrivals, True)
    assert not prefix["current"]["side"] and not prefix["sequential"]["side"]
    no_clock = compare(rows, arrivals, False)
    assert not no_clock["kernel_timing"]
    assert no_clock["current"] == no_clock["sequential"]
    assert not no_clock["current"]["radio_deferrals"]


@pytest.mark.parametrize("fault,reason", [
    ("delayed","Delayed robot packet"), ("held","Radio gap during tracking"),
    ("heading","Unexpected motion while neutral"), ("video","camera view"),
    ("speed","Body velocity"), ("disarmed","Headset disarmed")])
def test_simulated_decision_respects_faults(fault, reason):
    rows, arrivals = synthetic()
    idx = 640
    if fault in ("delayed","held"):
        rows[idx] = rows[idx]._replace(**{fault: True})
    elif fault == "disarmed":
        rows[idx] = rows[idx]._replace(reply=(3.193, None))
    elif fault == "video":
        rows[idx] = rows[idx]._replace(streak=0)
    else:
        fields = dict(BODY, **({"velocity": 1} if fault == "speed" else {"gimbal_angle": -370}))
        rows[idx] = rows[idx]._replace(samples=[(ROBOT, fields, 3.2)])
    result = compare(rows, arrivals, True)
    for model in ("current", "sequential"):
        assert reason in result[model]["stopped_by"]
        assert result[model]["gesture_to_decision_ms"] is None
        assert result[model]["side"] is None
