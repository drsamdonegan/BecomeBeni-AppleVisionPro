"""Standing video check with synthetic clocks, a fake camera and no network."""
import json

import pytest

pytest.importorskip("nebi")

from benibridge import standing_nod as nod, standing_video as sv
from test_standing_nod import BODY, MANUAL, feed, runtime  # noqa: F401


def play(body=lambda t, k: BODY, seconds=60, stop_at=None):
    """10 Hz status, 5 ms loop. Returns the trial, watch and every (time, step, request)."""
    watch, trial, sent = nod.Watch(), sv.VideoTrial(), []
    k = 0
    for i in range(int(seconds*200)):
        now = i*.005
        if i % 20 == 0:
            feed(watch, now, body(now, k), MANUAL)
        if stop_at is not None and abs(now-stop_at) < .0025:
            trial.stop(now, "Stopped in Terminal")
        trial.tick(now, watch)
        request = trial.request(now)
        watch.label = (trial.phase, request or 0)
        if request is not None:
            k = request
            sent.append((now, trial.step, request))
        if trial.phase == "done":
            break
    return trial, watch, sent


def test_sequence_holds_level_steps_16_each_way_and_ends_level():
    trial, _, sent = play()
    assert trial.complete and trial.reason is None and trial.phase == "done"
    order = []
    for _, step, _ in sent:
        if not order or order[-1] != step:
            order.append(step)
    assert order == [name for name, _, _ in sv.PLAN] + ["settle"]
    for name, base, seconds in sv.PLAN:
        times = [t for t, step, _ in sent if step == name]
        assert times[-1]-times[0] == pytest.approx(seconds, abs=.03)
        values = {k for _, step, k in sent if step == name}
        toward = -1 if base > 0 else 1 if base < 0 else -1
        assert values <= {base, base+toward} and base in values
    assert all(-nod.STEPS <= k <= nod.STEPS for _, _, k in sent)
    end = [k for _, step, k in sent if step == "settle"]
    assert end[-1] == 0 and all(abs(b-a) <= 1 for a, b in zip(end, end[1:]))


def test_every_request_is_an_audited_word(runtime):  # noqa: F811
    _, media = runtime
    frames = nod.words(media, nod.STEPS)
    _, _, sent = play()
    assert {k for _, _, k in sent} <= set(frames) and len(frames) == 33


def test_stop_returns_to_level_one_count_per_ramp():
    trial, _, sent = play(stop_at=22.5)       # during k16
    assert trial.reason == "Stopped in Terminal" and not trial.complete
    after = [(t, k) for t, step, k in sent if t >= 22.5]
    assert after[-1][1] == 0 and all(abs(b[1]-a[1]) <= 1 for a, b in zip(after, after[1:]))


def test_robot_problem_still_stops():
    trial, _, _ = play(body=lambda t, k: dict(BODY, robot_state=0 if t > 12 else 3))
    assert trial.reason and "not standing" in trial.reason


def test_camera_session_allows_only_the_folded_video_requests():
    calls = []

    class AppCore:
        pending = {}

        def request(self, path, data, **kwargs):
            calls.append(path)
            return len(calls)

    class Session(AppCore):
        def request(self, *args, **kwargs):
            raise nod.Stop("Requests disabled")

    core = sv.camera_session(Session)()
    core.query_video()
    core.live_video(True)
    core.key_picture()
    core.release_preview()
    assert calls == ["/cmd/vt/status", "/cmd/vt/set_mode", "/cmd/vt/req_iframe", "/cmd/vt/set_mode"]
    with pytest.raises(nod.Stop):
        core.request("/cmd/vt/status", b"")
    with pytest.raises(nod.Stop):
        core._video("/cmd/move", b"")
    with pytest.raises(nod.Stop):
        core.live_video(False)


class Preview:
    def __init__(self, status=0):
        self.auth_at = self.start_seq = None
        self.status, self.stop_owed, self.calls = status, False, []
        self.start_result, self.refreshes = None, 0

    def start_preview(self, now):
        self.calls.append(("start", round(now, 3)))
        if self.start_seq is None and now-self.auth_at >= 1.2:
            self.start_seq, self.stop_owed = 1, self.status != 1

    def check_start_reply(self):
        self.calls.append(("check", None))


class Recorder:
    def __init__(self):
        self.units = []

    def write(self, arrived, unit):
        self.units.append((arrived, unit))


class Decoder:
    def __init__(self):
        self.fed, self.decoded_at, self.counts, self.events = [], [], dict(decoded=0), []

    def feed(self, arrived, unit):
        self.fed.append(arrived)

    def poll(self):
        pass


def drive_link(status=0, stream=None):
    """VideoLink.update's camera servicing with the heartbeat part stubbed."""
    released = []

    class Core:
        def release_preview(self):
            released.append(True)

    link = object.__new__(sv.VideoLink)
    link.core, link.preview = Core(), Preview(status)
    link.camera = sv.Camera(Recorder(), Decoder(), more=1)
    link.requesting = False
    link.released, link.steps_log, link.log = False, [], []
    link.authenticated = True
    type(link).ready = property(lambda self: True)
    trial, watch = sv.VideoTrial(), nod.Watch()
    original = nod.StandingLink.update

    def heartbeat(self, trial, now):
        trial.tick(now, watch)
        k = trial.request(now)
        if k is not None:
            self.log.append((now, k))
    nod.StandingLink.update = heartbeat
    try:
        for i in range(int(40*200)):
            now = i*.005
            if i % 20 == 0:
                feed(watch, now)
            if stream and stream(now) and i % 3 == 0:
                link.camera.receive(1, b"x", 0, now)
            link.update(trial, now)
            if trial.phase == "done":
                break
    finally:
        nod.StandingLink.update = original
        del type(link).ready
    return trial, link, released


def test_camera_is_requested_only_while_level_in_camera_on_and_released_once():
    trial, link, released = drive_link()
    starts = [t for kind, t in link.preview.calls if kind == "start"]
    on = trial.began + next(ms for ms, text in trial.events if text == "camera on")/1000
    k16 = trial.began + next(ms for ms, text in trial.events if text == "k16")/1000
    assert starts and on-.01 <= min(starts) and max(starts) <= k16
    assert link.camera.requested_at == pytest.approx(on, abs=.01) and link.requesting
    assert released == [True] and link.camera.released_at is not None
    steps = {step for _, step in link.steps_log}
    assert {name for name, _, _ in sv.PLAN} <= steps


def test_a_stream_already_flowing_gets_no_camera_request():
    trial, link, released = drive_link(stream=lambda t: True)
    assert not link.requesting and link.preview.calls == [] and released == []
    assert link.camera.requested_at is not None and len(link.camera.pictures) > 1000


def test_camera_is_requested_after_the_stream_goes_quiet_for_1_2_s():
    trial, link, _ = drive_link(stream=lambda t: t < 7.0)
    starts = [t for kind, t in link.preview.calls if kind == "start"]
    assert link.requesting and min(starts) == pytest.approx(7.0+sv.QUIET, abs=.03)


def test_a_stream_already_on_is_left_on():
    _, link, released = drive_link(status=1)
    assert released == [] and link.camera.released_at is not None


def test_camera_joins_records_and_feeds_whole_pictures():
    recorder, decoder = Recorder(), Decoder()
    camera = sv.Camera(recorder, decoder, more=2)
    for i in range(30):
        camera.receive(1, b"x"*100, 2, i*.02)          # MORE segment
        camera.receive(1, b"y"*50, 0, i*.02+.001)      # last segment
    camera.receive(2, b"audio", 0, 1.0)                 # other streams are ignored
    assert len(camera.pictures) == 30 and camera.pictures[0][1] == 150 and len(camera.segments) == 60
    assert recorder.units[0] == (.001, b"x"*100 + b"y"*50) and len(decoder.fed) == 30
    camera.error(1.0, "a")
    camera.error(1.1, "b")
    camera.error(1.2, "a")
    assert [e[1] for e in camera.errors] == ["a", "b"]


def test_report_per_phase_pictures_heartbeats_status_and_tilt():
    trial, watch, sent = play(body=lambda t, k: dict(BODY, pitch_angle=-round(3.55*(k-4))))

    class Link:
        pass
    link = Link()
    link.steps_log = [(t, step) for t, step, _ in sent if step in [n for n, _, _ in sv.PLAN]][::4]
    link.preview, link.released, link.requesting = Preview(), True, False
    camera = sv.Camera(Recorder(), Decoder(), more=1)
    on = trial.began + next(ms for ms, text in trial.events if text == "camera on")/1000
    off = trial.began + next(ms for ms, text in trial.events if text == "camera off")/1000
    camera.requested_at, camera.released_at = on, off
    camera.pictures = [(on+.3+i/30, 4000) for i in range(int((off-on-.3)*30))]
    camera.decoder.decoded_at = [t+.02 for t, _ in camera.pictures]
    report = sv.video_report(watch, trial, link, camera, sent[-1][0])
    json.dumps(report, allow_nan=False)
    by = {p["phase"]: p for p in report["phases"]}
    assert set(by) == {name for name, _, _ in sv.PLAN}
    assert by["base"]["pictures"] == 0 and by["k16"]["pictures_per_s"] == pytest.approx(30, abs=1.5)
    assert by["k16"]["picture_spacing"]["median_ms"] == pytest.approx(33.3, abs=1)
    assert by["k16"]["heartbeats"]["median_ms"] == pytest.approx(20, abs=.5)
    assert by["k16"]["status"]["median_ms"] == pytest.approx(100, abs=1)
    assert report["first_picture"]["picture_ms"] == 300 and report["first_picture"]["decoded_ms"] == 320
    tilt = report["tilt_vs_range"]
    assert tilt["16"]["with_camera"] == pytest.approx(-4.1, abs=.25)
    assert tilt["-16"]["with_camera"] == pytest.approx(6.9, abs=.3)
    assert set(report["camera_edges"]) == {"camera_request", "camera_release"}
    assert report["camera_edges"]["camera_request"]["before"]["state"] == [3]


def test_spacing_counts_gaps():
    stats = sv.spacing([0, .02, .04, .09, .3])
    assert stats["count"] == 5 and stats["max_ms"] == 210 and stats["over_40_ms"] == 2
    assert stats["over_60_ms"] == 1 and stats["over_100_ms"] == 1
