"""Offline calibration in a generated room. No robot, headset or camera."""
import pytest

np = pytest.importorskip("numpy")
cv = pytest.importorskip("cv2")
pytest.importorskip("nebi")
pytest.importorskip("av")
from test_gimbal import LENS
from benibridge.wide_pan import WidePan, score

AXIS = np.array([-.002746, .969382, -.245541])
AXIS /= np.linalg.norm(AXIS)
PIVOT = np.array([-.03167, -.4714, -1.861])


def render(lens, axis, pivot, deg, depth=80):
    k = lens.k
    texture = np.random.default_rng(123).integers(0, 256, (720, 960), dtype=np.uint8)
    texture = cv.GaussianBlur(texture, (7,7), 1.4)
    r = cv.Rodrigues(axis*np.radians(deg))[0]
    c = (np.eye(3)-r) @ pivot
    h = k @ r.T @ (np.eye(3)-np.outer(c, [0., 0., 1/depth])) @ np.linalg.inv(k)
    gray = cv.warpPerspective(texture, h, (960, 720), borderValue=127)
    grid = np.indices((720, 960), np.float32)[::-1].transpose(1, 2, 0).copy()
    undistorted = cv.undistortPoints(grid.reshape(-1, 1, 2), k, lens.d, P=k).reshape(grid.shape)
    return cv.remap(gray, undistorted, None, cv.INTER_LINEAR)[90:-90]


def test_direct_matches_and_original_live_limits():
    trial = WidePan(LENS, AXIS, PIVOT)
    trial.picture(0, render(LENS, AXIS, PIVOT, 0))
    for i, deg in enumerate((40, -40, 1, 30), 1):
        trial.picture(i, render(LENS, AXIS, PIVOT, deg))
        assert trial.rows[-1]["deg"] == pytest.approx(deg, abs=.35)
    rays = trial.model.bearings(np.random.default_rng(5).uniform([300,150], [650,550], (250,2)))
    after = rays @ cv.Rodrigues(AXIS*np.radians(40))[0]
    assert trial.model.hinge_fit(rays, after) is None


def sequence(holds):
    return [dict(s=i*.25, deg=deg) for i,deg in enumerate(np.repeat(holds, 7).tolist())]


def test_required_holds_and_returns():
    assert score(sequence([0,40,0,-40,0]))["near_both_targets"]
    for seq in ([0,40,0,-33,0], [0,39,-40,0], [0,40,0], [0,-40,0,40,0],
                [0,40,0,-40,0,5], [0,40,0,-40,None], [0,40,0,-40,0,40]):
        assert not score(sequence(seq))["near_both_targets"]
    incomplete = score(sequence([0,40,4,-40,0]))
    assert not incomplete["near_both_targets"]
    assert incomplete["observed_extremes"]["left"]["deg"] == -40
    rows = sequence([0,40,0,-40,0])
    rows[10]["deg"] = None
    assert not score(rows)["near_both_targets"]


def test_no_detail_or_duplicate():
    trial = WidePan(LENS, AXIS, PIVOT)
    with pytest.raises(ValueError):
        trial.picture(0, np.zeros((540,960), np.uint8))
    trial = WidePan(LENS, AXIS, PIVOT)
    frame = render(LENS, AXIS, PIVOT, 0)
    trial.picture(0, frame)
    trial.picture(1, frame)
    assert trial.rows[-1]["deg"] is None
