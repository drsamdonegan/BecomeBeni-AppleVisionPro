import json
import pytest

from benibridge.pan_sight import SightCheck

cv = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")
scene = cv.GaussianBlur(np.random.default_rng(7).integers(0, 256, (288, 384), np.uint8), (5, 5), .85)


def frame(dx, dy=0, image=scene, noise=0):
    m = cv.getRotationMatrix2D((191.5, 143.5), dx*.08, 1)
    m[:, 2] += [dx, dy]
    return cv.imencode(".jpg", cv.warpAffine(image, m, (384, 288))+noise,
                       [cv.IMWRITE_JPEG_QUALITY, 61])[1].tobytes()


def test_signed_shift_uses_source_time_and_erases_pictures():
    check = SightCheck()
    packets = []
    for t in range(0, 7200, 40):
        if t in (1000, 5000):
            packets.extend([[t+i, 18 if t == 1000 else -18] for i in (0, 20, 40)])
        # Receipt predates decode by 80 ms.
        check.observe(t-80, frame(-4 if 1300 < t < 5300 else 0), packets)
    assert all(len(v[1]) <= 48 for v in check.windows.values())
    result = check.finish()
    assert not check.windows and not check.recent
    assert result["right"]["result"] == "right"
    assert result["left"]["result"] == "left"
    for side, expected in (("right", 4), ("left", -4)):
        assert result[side]["apparent_pan_px"] == pytest.approx(expected, abs=.2)
        assert result[side]["offsets_ms"][1] < 0
    assert len(json.dumps(result, allow_nan=False)) < 800


@pytest.mark.parametrize("after,result", [
    ([frame(0)]*3, "repeated picture"),
    ([frame(0, noise=1)]*3, "below threshold"),
    ([frame(3), frame(5), frame(6)], "unstable scene"),
    ([frame(4, 6)]*3, "uncertain scene"),
    ([frame(0, image=np.zeros_like(scene))]*3, "uncertain scene"),
    ([b"invalid"]*3, "invalid picture"),
    ([frame(4)], "insufficient pictures")
])
def test_no_direction_when_unreliable(after, result):
    check = SightCheck()
    check.observe(675, frame(0), [])
    check.observe(915, frame(0), [])
    for i, jpeg in enumerate(after):
        check.observe(1425+150*i, jpeg, [[1000, 18]])
    assert check.finish()["right"]["result"] == result


def test_direction_comparison_only_for_complete_stationary_trials():
    from benibridge.pan_sight import compare_directions
    r = dict(result="requests complete", gesture_sides=[1, -1],
             tracking=dict(comparable=True, interrupted_turns=0,
                           steps=[dict(frames=3, delta_tenths=q) for q in (11, -18)]),
             base=dict(samples=[[1, 0]], speed_events=[]),
             picture_shifts=dict(right=dict(result="right"), left=dict(result="left")))
    assert compare_directions(r) == "both directions agree"
    assert compare_directions(dict(r, status_fault="stop")) == "incomplete trial"
    assert compare_directions(dict(r, base=dict(samples=[[1, 1]]))) == "incomplete trial"
    assert compare_directions(dict(r, picture_shifts={})) == "inconclusive picture"
    r["picture_shifts"]["right"]["result"] = "left"
    assert compare_directions(r) == "picture and heading disagree"
    r["tracking"]["steps"][0]["delta_tenths"] = -11
    assert compare_directions(r) == "inconsistent heading"
