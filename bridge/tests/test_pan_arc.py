"""A second relative measurement never replaces the strict endpoint check."""
import json

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("cv2")
pytest.importorskip("av")
pytest.importorskip("nebi")
from test_wide_pan import AXIS, LENS, PIVOT, render
from benibridge.pan_arc import ArcReview, crosscheck, rotation
from benibridge.check_turn_video import read_movie


def test_crosscheck_drift_and_loss():
    keys = [dict(direct=None if d is None else dict(deg=d),
                 link=None if q is None else dict(deg=q))
            for d, q in [(0, None), (-34, -34), (None, -40), (None, 33), (-3, 36)]]
    crosscheck(keys)
    assert keys[2]["from_start_deg"] == -74
    assert keys[2]["from_end_deg"] == -72
    keys[2]["link"] = None
    keys[4]["link"] = None
    crosscheck(keys)
    for key in keys[2:4]:
        assert key["from_start_deg"] is None and key["from_end_deg"] is None


def test_feature_direction_and_lost_reference():
    trial = ArcReview(LENS, AXIS, PIVOT)
    frames = [render(LENS, AXIS, PIVOT, d) for d in (0, 40, -40)]
    ref, right, left = [trial.features(np.pad(a, ((90,90),(0,0)), mode="edge")) for a in frames]
    assert rotation(trial.model, ref, right)["deg"] == pytest.approx(40, abs=2)
    assert rotation(trial.model, ref, left)["deg"] == pytest.approx(-40, abs=2)
    assert rotation(trial.model, right, left) is None
    assert rotation(trial.model, None, ref) is None


def test_interruption_invalidates_flow_and_no_images_in_report():
    trial = ArcReview(LENS, AXIS, PIVOT)
    for t, d in [(0, 0), (.033, 1), (.233, 2), (.266, 3)]:
        trial.picture(t, render(LENS, AXIS, PIVOT, d))
    report = trial.report()
    assert report["flow_breaks"] == 1
    assert report["time_s_flow_deg"][1][1] == pytest.approx(1, abs=.2)
    assert report["time_s_flow_deg"][-1][1] is None
    assert report["keys"][-1]["link"] is None
    assert report["motion_authorized"] is False and report["diagnostic_only"]
    assert len(json.dumps(report, allow_nan=False)) < 1500


def test_strict_recording_analysis_still_excludes_proxies(tmp_path):
    path = tmp_path/"example.lrv"
    path.touch()
    with pytest.raises(ValueError, match="original"):
        read_movie(path, None, {})
