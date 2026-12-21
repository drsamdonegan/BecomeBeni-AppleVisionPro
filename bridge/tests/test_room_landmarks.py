"""Independent synthetic rays and clock checks for the offline pilot replay."""
import pytest

pytest.importorskip("nebi")
pytest.importorskip("av")
np = pytest.importorskip("numpy")
cv = pytest.importorskip("cv2")

from test_gimbal import LENS
from test_turn_validation import relative_trial, rendered
from benibridge import optics
from benibridge.recorded_pan import RoomReplay, landmark_report, select_frames, schedule_report


AXIS = np.array([0., np.cos(.23), -np.sin(.23)])
PIVOT = np.array([0., -np.sin(.23), -np.cos(.23)])
POINTS = np.float64(np.mgrid[210:800:15, 165:530:15].reshape(2, -1).T)


def measure(model, t, pan=1.25, distance=15., shift=0., roll=0., corrupt=False):
    model.begin(t)
    r = cv.Rodrigues(AXIS*np.radians(pan))[0]
    centre = (np.eye(3)-r) @ PIVOT
    b = (model.bearings(POINTS)*distance-centre) @ r @ cv.Rodrigues(np.radians([0., 0., roll]))[0]
    b[:, 0] += shift*b[:, 2]
    current = cv.projectPoints(b, np.zeros(3), np.zeros(3), LENS.k, LENS.d)[0].reshape(-1, 2)
    if corrupt:
        current[np.sum(np.floor(POINTS/32), axis=1) % 2 == 1, 1] += 4.
    return model.compare_matches(POINTS[::3], current[::3], POINTS, current, len(POINTS), len(POINTS))


def trained():
    model = RoomReplay(LENS, AXIS, PIVOT)
    for k in range(11):
        assert measure(model, k/20)
    assert model.landmarks.summary["features"] == len(POINTS)
    return model


@pytest.mark.parametrize("sign", [-1, 1])
def test_direct_recovery_separate_from_primary_and_requires_prior_map(sign):
    model = RoomReplay(LENS, AXIS, PIVOT)
    args = dict(pan=sign*2.5, roll=-.17*sign, shift=-.003*sign)
    assert measure(model, 0., **args) is None
    assert model.recovery is None
    model = trained()
    previous = model.landmarks.depths.copy()
    assert measure(model, .55, **args) is None
    assert model.issue == "Nearby scene or inconsistent depth"
    assert model.recovery["pan_deg"] == pytest.approx(sign*2.5, abs=.001)
    assert model.recovery["held_out"] == 500
    assert model.recovery["held_out_p90_deg"] < .001
    assert model.landmarks.depths == previous
    model.begin(.6)
    assert model.recovery is None
    assert measure(model, .55, **args, corrupt=True) is None
    assert model.recovery is None


@pytest.mark.parametrize("distance,shift", [(8., 0.), (8., -.003), (15., -.01)])
def test_near_surface_or_excessive_image_shift_after_good_map_is_rejected(distance, shift):
    m = trained()
    assert measure(m, .6, 2.5, distance, shift, -.17) is None
    assert m.recovery is None


def test_near_room_lost_pictures_or_too_small_baseline_cannot_train():
    for distance, pan, spacing in ((8., 1.2, .05), (15., .3, .05), (15., 1.3, .13)):
        m = RoomReplay(LENS, AXIS, PIVOT)
        for i in range(15):
            measure(m, i*spacing, pan, distance)
        assert m.landmarks.summary is None
        assert not m.landmarks.depths


@pytest.mark.parametrize("age,distance,expected", [(.115, 15., True), (.12, 15., False),
                                                  (.05, 8., False), (0., 15., False)])
def test_second_view_checks_measured_range_and_expires(age, distance, expected):
    model = trained()
    landmarks = model.landmarks
    landmarks.recent.clear()
    a = model.bearings(POINTS)
    def rays(deg):
        r = cv.Rodrigues(AXIS*np.radians(deg))[0]
        b = (a*distance-(np.eye(3)-r)@PIVOT)@r
        return b/np.linalg.norm(b, axis=1)[:, None]
    landmarks.remember(.7, POINTS, POINTS, rays(5.), np.radians(5.), 0.)
    train = np.sum(np.floor(POINTS/32), axis=1) % 2 == 0
    result = landmarks.recent_check(
        .7+age, POINTS, POINTS, a, rays(2.5), np.full(len(a), 1/15.), train,
        len(a), AXIS, PIVOT, (np.radians(2.5), 0.), np.radians(2.5), model.hinge_fit)
    assert bool(result) is expected
    if expected:
        assert result["delta_deg"] == pytest.approx(-2.5, abs=.001)
        assert result["preferred"] == result["held_out"]


def test_higher_resolution_chart_retry_matches_pixel_centres_and_requires_opening(monkeypatch):
    trial = relative_trial()
    raw = np.zeros((2160, 3840), np.uint8)
    frame = rendered(0.)
    view = optics.detect(trial.reader, frame)
    def detect(reader, image):
        if image.shape[1] == 3840:
            def large(x):
                return (x - [0., 90.] + .5)*4 - .5
            return optics.View(view.ids, large(view.xy), large(view.quad))
        return None
    monkeypatch.setattr(optics, "detect", detect)
    trial.rows.append({})
    assert trial.detect_chart(raw, frame, 90) is None
    trial.reference = trial.anchor
    converted = trial.detect_chart(raw, frame, 90)
    assert converted.xy == pytest.approx(view.xy, abs=.0001)
    assert converted.quad == pytest.approx(view.quad, abs=.0001)
    assert trial.rows[-1]["chart_retry_width"] == 3840
    assert trial.detect_chart(raw[::4, ::4], frame, 90) is None


def test_report_retains_veto_and_missing_chart_and_never_fills_with_future_pixels():
    rows = [dict(s=i/60, chart=.2*i, room=.2*i) for i in range(90)]
    for i in range(20, 50):
        rows[i].update(room=None, landmark=dict(pan_deg=.2*i))
    rows[32]["chart"] = None
    report = landmark_report(rows, {})
    assert report["recovered"] == 29 and report["counts"]["paired"] == 89
    assert report["max_pair_gap_ms"] == 33.33
    assert not report["comparison"]["accepted"] and rows[20]["room"] is None
    assert rows[32]["chart"] is None
    assert schedule_report([], True) is None


def test_preview_width_discards_high_resolution_before_detection_and_checks_repeats(monkeypatch):
    trial = relative_trial()
    trial.preview_width = True
    raw = np.zeros((2160, 3840), np.uint8)
    with pytest.raises(ValueError, match="960"):
        trial.picture(0., raw[:360, :640])
    observed = []
    def detect(reader, image):
        observed.append(image.shape)
        return None
    monkeypatch.setattr(optics, "detect", detect)
    trial.reference = trial.anchor
    trial.picture(0., raw)
    raw[0, 0] = 1
    trial.picture(.02, raw)
    assert observed == [(720, 960), (1440, 1920)]
    assert trial.rows[-1]["issue"] == "Repeated picture"
    assert trial.report()["preview_width"]


def test_burst_scheduling_is_causal_and_still_reports_missing_observations():
    rows = [dict(s=i/60, room=.2*i if not 30 <= i < 40 else None) for i in range(90)]
    full = list(select_frames(rows, 0.))
    assert list(select_frames(rows[:45], 0.)) == [r for r in full if r["s"] < .75]
    assert schedule_report(rows, True)["phases_with_gaps"] == 10
    quiet = [dict(r, room=0.) for r in rows]
    assert list(select_frames(quiet, .5)) == list(select_frames(quiet, .5, burst=False))
