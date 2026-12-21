"""Physical turn comparison with synthetic geometry. No robot connection."""
import json
import subprocess
import sys

import pytest

pytest.importorskip("nebi")
pytest.importorskip("av")
np = pytest.importorskip("numpy")
cv = pytest.importorskip("cv2")

from test_gimbal import LENS, TARGET, panel, status
from test_live_pose import AXIS, fresh, scene
from benibridge import check_turn, optics, review_turn, turn_validation as turn
from benibridge.recorded_pan import RecordedTurn, RoomReplay, interruptions, subsample

ROOM = scene(842)
PIVOT = (0., 0., -1.)


def rendered(deg, room=True, background_deg=None, depth=14.):
    k = LENS.k
    angle = deg if background_deg is None else background_deg
    rot = cv.Rodrigues(np.radians([0., angle, 0.]))[0]
    gray = cv.warpPerspective(ROOM, k @ rot.T @ np.linalg.inv(k), (960, 720)) if room else np.full_like(ROOM, 160)
    board = cv.Rodrigues(np.float64([.22, -.14, .02]))[0]
    turning = cv.Rodrigues(np.radians([0., deg, 0.]))[0]
    centre = (np.eye(3)-turning) @ PIVOT
    offset = np.array([0., .6, depth]) - board @ [4., 2.5, 0.] - centre
    h = k @ turning.T @ np.column_stack((board[:, :2], offset))
    wide = np.pad(TARGET, 80, constant_values=240)
    pixels = np.array([[1/200, 0., -.3975], [0., 1/200, -.3975], [0., 0., 1.]])
    sub = np.array([[3., 0, 1.], [0, 3., 1.], [0, 0, 1.]])
    layer = cv.warpPerspective(wide, sub @ h @ pixels, (2880, 2160), borderValue=128)
    layer = cv.resize(layer, (960, 720), interpolation=cv.INTER_AREA)
    gray[layer != 128] = layer[layer != 128]
    return cv.GaussianBlur(gray, (3, 3), .55)


def test_reference_requires_surrounding_room_and_fresh_zero_speed():
    hold = check_turn.ReferenceHold(panel(), LENS, AXIS, PIVOT)
    alone = rendered(0., room=False)
    good = rendered(0.)
    for i in range(25):
        status(hold, i/10)
        hold.picture(fresh(alone, i), i/10+.01)
    assert hold.framing and not hold.support["ready"] and not hold.samples
    for i in range(25, 80):
        status(hold, i/10)
        hold.picture(fresh(good, i), i/10+.01)
        if hold.stopped():
            break
    assert hold.done and not hold.failure and hold.support["ready"]
    assert hold.image is None and hold.model.reference is None
    assert hold.finish(i, i)["samples"] >= 12


def test_reference_rejects_unsafe_status_and_repeated_pixels():
    hold = check_turn.ReferenceHold(panel(), LENS, AXIS, PIVOT)
    frame = rendered(0.)
    for i in range(50):
        status(hold, i/10)
        hold.picture(frame, i/10+.01)
    assert not hold.done
    status(hold, 6., locked=0)
    assert hold.failure and "locked" in hold.failure


def test_mask_removes_board_and_keeps_room_descriptors_outside_it():
    image = rendered(0.)
    pose = LENS.locate(optics.detect(optics.detector(), image))
    background, exclude = turn.room_only(LENS, pose, image)
    assert optics.detect(optics.detector(), background) is None
    model = turn.ScenePan(LENS, AXIS, PIVOT)
    assert model.seed(background, exclude=exclude)
    clearance = cv.distanceTransform(cv.bitwise_not(exclude), cv.DIST_C, 3)
    assert min(clearance[round(y), round(x)] for x, y in model.reference[0]) >= 28.


def comparison():
    reference = LENS.locate(optics.detect(optics.detector(), rendered(0.)))
    return turn.Turn(LENS, AXIS, PIVOT, dict(rotation=reference.rotation, camera_xyz=reference.camera_xyz))


def path():
    return np.interp(np.arange(181)/20, [0, 1.6, 3., 3.8, 5.5, 6.2, 7.7, 9.],
                     [0, 0, 4., 4., -4., -4., 0., 0.])


def test_score_requires_the_trajectory_and_direction():
    rows = [dict(s=i/20, chart=x, room=x) for i, x in enumerate(path())]
    assert turn.score(rows)["accepted"]
    for revised in ([dict(r, room=-r["chart"]) for r in rows],
                    [r for r in rows if abs(r["chart"]) in (0, 4)],
                    [dict(r, chart=round(r["chart"]), room=round(r["room"])) for r in rows],
                    [dict(r, room=None if 4.3<r["s"]<4.8 else r["room"]) for r in rows],
                    [dict(r, chart=0., room=0.) for r in rows], rows[:125]):
        assert not turn.score(revised)["accepted"]


def test_rendered_turn_checks_the_room_against_a_separate_fixed_chart():
    trial = comparison()
    for i, deg in enumerate(path()):
        trial.picture(i/20, fresh(rendered(deg), i))
    report = trial.report()
    assert report["result"]["accepted"], (report["result"], report["issues"])
    assert not report["motion_authorized"]
    assert not report["independent_encoder"]


def test_starting_frame_change_and_duplicate_times_are_refused():
    trial = comparison()
    with pytest.raises(ValueError, match="reference"):
        for i in range(19):
            trial.picture(i/20, fresh(rendered(3), i))
    trial = comparison()
    trial.picture(0., rendered(0))
    with pytest.raises(ValueError, match="order"):
        trial.picture(0., rendered(2))


def test_original_video_is_scored_by_presentation_time_and_without_an_audio_track(tmp_path):
    from benibridge.check_turn_video import read_movie
    # Encode a small test recording separately, as the owner movie decoder would.
    encode = """
import av, sys, numpy as np
with av.open(sys.argv[1], 'w') as out:
    video=out.add_stream('libx264', rate=20)
    video.width,video.height=960,540
    video.pix_fmt='yuv420p'
    video.options={'preset':'ultrafast','crf':'16','bf':'2'}
    while data:=sys.stdin.buffer.read(960*540):
        img=np.frombuffer(data,np.uint8).reshape(540,960)
        for p in video.encode(av.VideoFrame.from_ndarray(img,format='gray')):
            out.mux(p)
    for p in video.encode():
        out.mux(p)
"""
    movie = tmp_path/"generated.mp4"
    with subprocess.Popen([sys.executable, "-c", encode, str(movie)], stdin=subprocess.PIPE) as writer:
        for i, angle in enumerate(path()):
            image = rendered(angle)[90:630]
            image[5:22, i*4:i*4+20] = 0
            writer.stdin.write(image.tobytes())
        writer.stdin.close()
        assert writer.wait(timeout=10) == 0
    trial, report = comparison(), {}
    read_movie(movie, trial, report)
    assert report["video"]["size"] == [960, 540]
    assert [r["s"] for r in trial.rows] == pytest.approx(np.arange(181)/20)
    result = trial.report()
    assert result["result"]["accepted"], (result["result"],result["issues"])
    json.dumps(result, allow_nan=False)


def test_held_room_does_not_follow_moving_chart_or_frozen_frame():
    trial = comparison()
    fixed = rendered(0)
    for i in range(18):
        trial.picture(i/20, fresh(fixed, i))
    trial.picture(.9, rendered(4., background_deg=0.))
    row = trial.rows[-1]
    assert row["chart"] == pytest.approx(4., abs=.6)
    assert row["room"] is None or abs(row["room"]) < .15
    trial.picture(.95, rendered(4., background_deg=0.))
    assert trial.rows[-1]["issue"] == "Repeated picture"


def test_pilot_setup_requires_a_small_chart_and_uses_recorded_crop(monkeypatch):
    model = turn.ScenePan(LENS, AXIS, PIVOT)
    detect = model.features
    def check_mask(gray, *, exclude):
        assert np.all(gray[:90] == 127) and np.all(gray[-90:] == 127)
        assert np.all(exclude[:91]) and np.all(exclude[-91:])
        return detect(gray, exclude=exclude)
    monkeypatch.setattr(model, "features", check_mask)
    for depth, ready in ((9., False), (14., True)):
        frame = rendered(0, depth=depth)
        pose = LENS.locate(optics.detect(optics.detector(), frame))
        support = turn.pilot_support(model, frame, pose)
        assert support["too_close"] is not ready and support["ready"] is ready


def diagnostic():
    pose = comparison().anchor
    return review_turn.MotionReview(LENS, AXIS, PIVOT,
                                    dict(rotation=pose.rotation, camera_xyz=pose.camera_xyz))


def test_diagnostic_distinguishes_preflight_and_recording_and_cannot_pass():
    review = diagnostic()
    for i, angle in enumerate(np.interp(np.arange(43), [0, 6, 16, 28, 36, 42], [-2, -2, 4, -4, 1, 1])):
        review.picture(i/20, fresh(rendered(angle)[90:630], i))
    report = review.report()
    assert not report["accepted"] and not report["motion_authorized"]
    assert report["diagnostic_only"] and not report["independent_encoder"]
    metrics = report["summary"]
    assert metrics["segments"] == 1 and metrics["fixed_room_fixes"] > 10
    assert metrics["opening_chart_deg"] == pytest.approx(-2., abs=.4)
    assert metrics["return_delta_deg"] == pytest.approx(3., abs=.45)
    for key in ("strip_deg", "free_deg"):
        assert metrics[key]["max"] == pytest.approx(6., abs=.3)
        assert metrics[key]["min"] == pytest.approx(-2., abs=.3)
    json.dumps(report, allow_nan=False)


def test_diagnostic_does_not_chain_through_lost_room_or_time_gap():
    review = diagnostic()
    with pytest.raises(ValueError, match="No decoded"):
        review.report()
    review.picture(0., rendered(0.))
    review.picture(.05, rendered(1.))
    review.picture(.10, np.zeros_like(ROOM))
    review.picture(.15, rendered(2.))
    review.picture(.65, rendered(3.))
    with pytest.raises(ValueError, match="timestamps"):
        review.picture(.65, rendered(3.))
    report = review.report()
    assert report["summary"]["segments"] == 4
    assert "strip_deg" not in report["summary"]
    assert report["samples"][2]["chart_deg"] is None
    assert report["samples"][-1]["strip_deg"] == 0.
    assert not report["accepted"]


def test_duplicate_images_cannot_extend_a_diagnostic_hold():
    review = diagnostic()
    frame = rendered(0.)
    for i in range(12):
        review.picture(i/20, frame)
    result = review.report()["summary"]
    assert result["chart_fixes"] == 1
    assert result["long_pose_gaps_s"] == [[0., .55]]
    assert "return_delta_deg" not in result and "strip_deg" not in result


def relative_trial():
    p = comparison().anchor
    return RecordedTurn(LENS, AXIS, PIVOT, dict(rotation=p.rotation, camera_xyz=p.camera_xyz))


def test_only_relative_check_allows_a_small_hinge_consistent_handoff():
    relative = relative_trial()
    for i, deg in enumerate(path()):
        relative.picture(i/20, fresh(rendered(deg+2.5)[90:630], i))
    report = relative.report()
    assert not report["accepted"] and not report["motion_authorized"]
    assert report["diagnostic_only"] and not report["independent_encoder"]
    assert not report["registration"]["preflight_within_limit"]
    assert report["registration"]["handoff_deg"] == pytest.approx(2.5, abs=.4)
    assert report["comparison"]["accepted"], (report["comparison"], report["issues"])
    assert report["max_pair_gap_ms"] <= 250
    json.dumps(report, allow_nan=False)


@pytest.mark.parametrize("angle,depth", [(0., 11.), (7., 14.)])
def test_relative_check_rejects_a_moved_screen_or_large_initial_turn(angle, depth):
    relative = relative_trial()
    image = rendered(angle, depth=depth)
    with pytest.raises(ValueError, match="measured hinge"):
        for i in range(21):
            relative.picture(i/20, fresh(image, i))
    assert relative.model.reference is None


def test_wider_match_uses_room_only_and_refuses_missing_detail():
    trial = relative_trial()
    static = rendered(0)
    for i in range(18):
        trial.picture(i/20, fresh(static, i))
    trial.picture(.9, rendered(4., background_deg=0.))
    moved = trial.rows[-1]
    assert moved["chart"] == pytest.approx(4., abs=.6)
    assert moved["room"] is None or abs(moved["room"]) < .15
    trial.picture(.95, rendered(4., room=False))
    assert trial.rows[-1]["room"] is None
    assert not trial.report()["comparison"]["accepted"]


def test_offline_room_roll_uses_the_bearings_and_vetoes_large_rotations():
    model = RoomReplay(LENS, AXIS, PIVOT)
    pixels = np.float64(np.mgrid[170:660:24, 145:560:24].reshape(2, -1).T)
    for roll in (.3, 1.2):
        r = cv.Rodrigues(np.radians([0., 5., 0.]))[0] @ cv.Rodrigues(np.radians([0., 0., roll]))[0]
        current = model.bearings(pixels) @ r
        after = cv.projectPoints(current, np.zeros(3), np.zeros(3), LENS.k, LENS.d)[0].reshape(-1, 2)
        coarse = model._initial_rotation(pixels, after, len(pixels))
        if roll > .5:
            assert coarse is None
        else:
            assert np.degrees(coarse) == pytest.approx([5., roll], abs=1e-5)


@pytest.mark.parametrize("pan,roll", [(4., -.2), (-5., .3)])
def test_depth_fit_compensates_roll_and_rejects_a_coherent_near_wall(pan, roll):
    axis = np.array([0., np.cos(.23), -np.sin(.23)])
    pivot = np.array([0., -np.sin(.23), -np.cos(.23)])
    model = RoomReplay(LENS, axis, pivot)
    pixels = np.float64(np.mgrid[210:800:15, 165:530:15].reshape(2, -1).T)
    turn = cv.Rodrigues(axis*np.radians(pan))[0]
    camera = turn @ cv.Rodrigues(np.radians([0., 0., roll]))[0]
    for depth in (8., 40.):
        shifted = (model.bearings(pixels)*depth - (np.eye(3)-turn) @ pivot) @ camera
        after = cv.projectPoints(shifted, np.zeros(3), np.zeros(3), LENS.k, LENS.d)[0].reshape(-1, 2)
        fit = model.compare_matches(pixels[::3], after[::3], pixels, after, len(pixels), len(pixels))
        if depth == 8:
            assert fit is None and "depth" in model.issue
        else:
            assert fit.pan_deg == pytest.approx(pan, abs=.01)
            assert model.roll_deg == pytest.approx(roll, abs=.01)
            assert fit.sectors >= 5
        assert model.compare_matches(pixels[::3], after[::3], pixels, after,
                                     3*len(pixels), len(pixels)) is None


def test_depth_fit_needs_a_well_conditioned_scene():
    model = RoomReplay(LENS, AXIS, PIVOT)
    rays = np.array([[0., 0., 1.]]*70)
    assert model.hinge_fit(rays, rays) is None


def test_reported_freshness_cannot_use_a_missing_room_angle():
    rows = [dict(s=i/60, chart=i/10, room=i/10 if i <= 20 or i >= 40 else None)
            for i in range(61)]
    gaps = interruptions([r for r in rows if r["room"] is not None])
    assert len(gaps) == 1 and gaps[0]["ms"] == 333.33 and gaps[0]["chart_change_deg"] == 2.
    availability = subsample(rows)
    assert availability["phases"] == 10
    assert availability["gaps_range"] == [1, 1]
    assert min(availability["longest_ms_range"]) >= gaps[0]["ms"]
    assert subsample([]) is None
    assert subsample(rows[22:38]) is None
