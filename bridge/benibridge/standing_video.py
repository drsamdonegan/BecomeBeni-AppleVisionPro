"""Standing video check: does Beni's camera keep flowing while it stands under Mac pitch heartbeats?

Mac only. No headset. The Mac takes a standing Beni as RANGE does, holds level, then asks for
the paired camera preview with exactly the folded LIVE path's video requests (stream status,
temporary live video only if nothing arrives, up to three complete pictures; on the way out
the temporary video is switched off again if the Mac switched it on). If pictures already arrive,
no camera request is made at all; requests are made only while the request is held level. With
the camera on, Beni steps k = 16, 4, -16, 4, 16, -16, 4 for 2 s each. Every picture is recorded
raw with its Mac arrival time, and after the run the picture shift is measured from that file
against Beni's reported pitch. Only the audited pitch words are ever sent; every robot-side
stop is the same as RANGE.
"""
from __future__ import annotations

import json
import os
import select
import signal
import socket
import statistics
import sys
import time
from pathlib import Path

from . import paired, paired_runtime, pilot, video_measure as vm
from .standing_nod import (Range, RANGE_DITHER, STEPS, StandingLink, Stop, Watch, analyse, words)

NEUTRAL = 4
BASE, CAMERA, STEP, OFF = 5., 15., 2., 3.
TILTS = [("k16", 16), ("k4", NEUTRAL), ("k-16", -16), ("k4 b", NEUTRAL), ("k16 b", 16),
         ("k-16 b", -16), ("k4 c", NEUTRAL)]
PLAN = ([("base", NEUTRAL, BASE), ("camera on", NEUTRAL, CAMERA)]
        + [(name, k, STEP) for name, k in TILTS] + [("camera off", NEUTRAL, OFF)])
SNAPSHOTS = {"camera on": "level", "k16": "k16", "k-16": "k-16"}
STEADY = 1.0                  # last seconds of a phase used for its steady values
QUIET = 1.2                   # seconds without a picture before the camera is requested
RANGE_TILT = {16: -5.2, -16: 5.4}   # RANGE 20 December 15:38, reported pitch at k=+-16
CAMERA_PATHS = ("/cmd/vt/status", "/cmd/vt/req_iframe", "/cmd/vt/set_mode")


class VideoTrial(Range):
    """RANGE's state machine and keep-alive with this check's plan. k stays within +-16."""

    def __init__(self):
        super().__init__()
        self.plan = list(PLAN)

    @property
    def step(self):
        if self.phase in ("check", "settle", "done"):
            return self.phase
        return self.plan[self.index][0]


def camera_session(Session):  # noqa: N803
    """Add only the folded LIVE path's video requests to the request-free session."""
    base = Session.__mro__[1]

    class CameraSession(Session):
        def _video(self, path, data, **kwargs):
            if path not in CAMERA_PATHS:
                raise Stop("Requests disabled")
            return base.request(self, path, data, **kwargs)

        def query_video(self):
            return self._video("/cmd/vt/status", paired.video_data("status_req", version=1))

        def reply(self, seq, name, field):
            return paired.video_reply(self, seq, name, field)

        def key_picture(self):
            seq = self._video("/cmd/vt/req_iframe", paired.video_data("req_iframe", version=1),
                              topic="app/cmd/vt/req_iframe")
            self.pending.pop(seq, None)

        def live_video(self, enabled):
            if enabled is not True:
                raise Stop("Invalid temporary preview request")
            return self._video("/cmd/vt/set_mode", paired.video_data("set_mode_req", mode=1))

        def release_preview(self):
            return self._video("/cmd/vt/set_mode", paired.video_data("set_mode_req", mode=0))

    return CameraSession


class Camera:
    """Every picture: joined, recorded raw with its Mac arrival time, and counted live."""

    def __init__(self, recorder, decoder, more):
        self.recorder, self.decoder = recorder, decoder
        self.units = vm.Units(more)
        self.segments = []            # Mac arrival of each video segment
        self.pictures = []            # (Mac time, bytes) of each complete access unit
        self.requested_at = self.released_at = None
        self.errors = []

    def error(self, now, text):
        if not any(e[1] == text for e in self.errors[-4:]):
            self.errors.append([round(now, 3), text])

    def receive(self, stream, data, flags, arrived):
        if stream != 1 or not data or flags is None:
            return
        self.segments.append(arrived)
        done = self.units.add(data, flags, arrived)
        if done is None:
            return
        first, unit = done
        self.pictures.append((arrived, len(unit)))
        try:
            self.recorder.write(arrived, unit)
        except OSError as exc:
            self.error(arrived, f"raw recording {type(exc).__name__}")
        self.decoder.feed(arrived, unit)

    def poll(self):
        self.decoder.poll()

    @property
    def decoded(self):
        return self.decoder.decoded_at


class VideoLink(StandingLink):
    """StandingLink unchanged, plus the paired preview and a log of each heartbeat's step."""

    def __init__(self, send, identity, watch, transport, media, camera):
        super().__init__(send, identity, watch, transport, media, STEPS, extend=camera_session)
        self.camera = camera
        self.preview = paired.PreviewStartup(self.core)
        self.steps_log = []           # (Mac time, step) of every heartbeat sent
        self.released = False
        self.requesting = False       # set once pictures stopped for QUIET s in "camera on"

        def receive(stream, data, flags=None):
            if self.ready:
                if stream == 1 and data and flags is not None:
                    self.preview.segments[1] += 1
                camera.receive(stream, data, flags, self.received)
        self.core.ucp.on_media = receive

    def update(self, trial, now):
        step = trial.step
        level = trial.k in (NEUTRAL, NEUTRAL-1)
        if self.ready and step == "camera on" and level:
            if self.camera.requested_at is None:
                self.camera.requested_at = now    # when the camera was wanted
            last = self.camera.pictures[-1][0] if self.camera.pictures else None
            if not self.requesting and (last is None or now-last >= QUIET):
                self.requesting = True            # nothing arriving: the folded LIVE requests
                self.preview.auth_at = now
        if self.requesting and self.ready and step == "camera on" and level:
            self.preview.start_preview(now)       # status, start if needed, key pictures
        elif self.preview.start_seq is not None:
            self.preview.check_start_reply()      # a late refusal is still reported
        if (self.ready and step == "camera off" and not self.released
                and self.camera.requested_at is not None):
            self.released = True
            self.camera.released_at = now
            if self.preview.stop_owed:
                self.preview.stop_owed = False
                self.core.release_preview()
        count = len(self.log)
        super().update(trial, now)
        if len(self.log) > count:
            self.steps_log.append((self.log[-1][0], step))

    def close(self):
        try:
            if self.preview.stop_owed and self.ready:
                self.preview.stop_owed = False
                self.core.release_preview()
        finally:
            super().close()


def spacing(times):
    gaps = sorted(b-a for a, b in zip(times, times[1:]))
    if not gaps:
        return None
    return dict(count=len(times), median_ms=round(statistics.median(gaps)*1000, 1),
                p95_ms=round(gaps[int(.95*(len(gaps)-1))]*1000, 1), max_ms=round(gaps[-1]*1000, 1),
                **{f"over_{n}_ms": sum(1 for g in gaps if g > n/1000) for n in (40, 60, 100)})


def span(values):
    values = [v for v in values if v is not None]
    return dict(min=min(values), max=max(values)) if values else None


def phases(trial, end):
    """(name, start, end) in Mac time from the trial's events."""
    out = []
    marks = [(trial.began + ms/1000, text) for ms, text in trial.events]
    names = [name for name, _, _ in trial.plan]
    starts = [(t, "base" if text == "status steady, level heartbeats begin" else text)
              for t, text in marks if text in names or text.startswith("status steady")]
    for i, (t, name) in enumerate(starts):
        later = [tt for tt, text in marks if tt > t and (text in names or text == "sequence finished"
                                                       or text.startswith("stopped"))]
        out.append((name, t, later[0] if later else end))
    return out


def video_report(watch, trial, link, camera, end):
    """Per phase: pictures, decoding, heartbeats, status and Beni's state."""
    table = []
    for name, start, stop in phases(trial, end):
        rows = [r for r in watch.rows if start <= r[0] < stop]
        pics = [t for t, _ in camera.pictures if start <= t < stop]
        sizes = [n for t, n in camera.pictures if start <= t < stop]
        decoded = [t for t in camera.decoded if start <= t < stop]
        beats = [t for t, step in link.steps_log if start <= t < stop]
        seconds = max(stop-start, 1e-9)
        pitch = [r[5]/10 for r in rows if r[5] is not None]
        tail = [r[5]/10 for r in rows if r[5] is not None and r[0] >= stop-1.0]
        table.append(dict(
            phase=name, seconds=round(seconds, 2),
            pictures=len(pics), pictures_per_s=round(len(pics)/seconds, 1), picture_spacing=spacing(pics),
            picture_bytes=dict(median=int(statistics.median(sizes)), max=max(sizes)) if sizes else None,
            decoded=len(decoded), decoded_per_s=round(len(decoded)/seconds, 1),
            heartbeats=spacing(beats), heartbeats_per_s=round(len(beats)/seconds, 1),
            status=spacing([r[0] for r in rows]),
            state=sorted({r[3] for r in rows if r[3] is not None}),
            height=span([r[8] for r in rows]), pitch_deg=span(pitch),
            pitch_last_1s_median_deg=round(statistics.median(tail), 2) if tail else None,
            roll_deg=span([r[6]/10 if r[6] is not None else None for r in rows]),
            speed_cm_s=span([r[4] for r in rows])))
    first = None
    if camera.requested_at is not None:
        later = [t for t, _ in camera.pictures if t >= camera.requested_at]
        dec = [t for t in camera.decoded if t >= camera.requested_at]
        first = dict(picture_ms=round((later[0]-camera.requested_at)*1000) if later else None,
                     decoded_ms=round((dec[0]-camera.requested_at)*1000) if dec else None)
    tilt = {}
    for name, k in (("k16", 16), ("k-16", -16)):
        row = next((p for p in table if p["phase"] == name), None)
        if row and row["pitch_last_1s_median_deg"] is not None:
            tilt[str(k)] = dict(with_camera=row["pitch_last_1s_median_deg"], range=RANGE_TILT[k],
                                difference=round(row["pitch_last_1s_median_deg"]-RANGE_TILT[k], 2))
    edges = {}
    for label, at in (("camera_request", camera.requested_at), ("camera_release", camera.released_at)):
        if at is None:
            continue
        before = [r for r in watch.rows if at-1 <= r[0] < at]
        after = [r for r in watch.rows if at <= r[0] < at+1]
        edges[label] = {side: dict(state=sorted({r[3] for r in rs if r[3] is not None}),
                                   height=span([r[8] for r in rs]),
                                   pitch_deg=span([r[5]/10 if r[5] is not None else None for r in rs]))
                        for side, rs in (("before", before), ("after", after))}
    preview = link.preview
    return dict(
        phases=table, first_picture=first, tilt_vs_range=tilt, camera_edges=edges,
        camera_requests=dict(status_ready=preview.status, live_video_requested=preview.start_seq is not None,
                             live_video_reply=preview.start_result, key_requests=preview.refreshes,
                             release_requested=link.released and preview.start_seq is not None
                             and preview.status != 1),
        decode_errors=camera.errors,
        pictures_before_request=sum(1 for t, _ in camera.pictures
                                    if camera.requested_at is None or t < camera.requested_at),
        camera_requests_made=link.requesting,
        decoder=dict(camera.decoder.counts, events=camera.decoder.events))


def measure(raw_path, watch, trial, link, folder, stamp):
    """After the run: decode the raw file, picture shift against the level reference."""
    marks = {name: (start, stop) for name, start, stop in phases(trial, float("inf"))}
    if "camera on" not in marks:
        return dict(measured=False, reason="no camera phase"), {}
    on_start, on_stop = marks["camera on"]
    ref_at = on_stop - STEADY/2
    wanted = {label: marks[name][1] - STEADY/2 for name, label in SNAPSHOTS.items() if name in marks}
    reference = None                               # pass 1: the level reference picture
    for t, luma in vm.iter_luma(raw_path, keep=lambda t: on_start <= t < on_stop):
        if reference is None or abs(t-ref_at) < abs(reference[0]-ref_at):
            reference = (t, luma)
    if reference is None:
        return dict(measured=False, reason="no decodable pictures in camera on"), {}
    ref_t, reference = reference
    stats, shifts, near = {}, [], {}
    for t, luma in vm.iter_luma(raw_path, keep=lambda t: on_start <= t, stats=stats):
        dy, dx, q = vm.phase_shift(reference, luma)
        shifts.append((t, dy, dx, q))
        for label, at in wanted.items():           # keep only the snapshot pictures
            if label not in near or abs(t-at) < abs(near[label][0]-at):
                near[label] = (t, luma)
    errors = stats.get("errors", 0)
    pictures = shifts
    pitch = [(r[0], r[5]/10) for r in watch.rows if r[5] is not None and r[0] >= on_start]
    steady, table = [], []
    for name, (start, stop) in marks.items():
        if start < on_start or name in ("camera off",):
            continue
        ys = [dy for t, dy, _, q in shifts if stop-STEADY <= t < stop and q > .05]
        xs = [dx for t, _, dx, q in shifts if stop-STEADY <= t < stop and q > .05]
        ps = [v for t, v in pitch if stop-STEADY <= t < stop]
        if ys and ps:
            row = dict(phase=name, pitch_deg=round(statistics.median(ps), 2),
                       shift_y_px=round(statistics.median(ys), 2), shift_x_px=round(statistics.median(xs), 2),
                       pictures=len(ys))
            table.append(row)
            steady.append((row["pitch_deg"], row["shift_y_px"]))
    fit = vm.calibrate(shifts, steady)
    sign = -1 if fit and fit["px_per_deg"] < 0 else 1   # picture shift in degrees-like sense
    picture = [(t, sign*dy) for t, dy, _, q in shifts if q > .05]
    lag_pitch = vm.best_lag(pitch, picture)
    sent = [(t, k) for t, k in link.log if t >= on_start]
    lag_sent = vm.best_lag([(t, -float(k)) for t, k in sent], picture, early=-.2, late=.8)
    keep, kept = near, {}
    for label, (t, luma) in keep.items():
        fname = f"Beni-standing-video-{stamp}-{label}.jpg"
        try:
            with open(folder / fname, "xb", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                out.write(vm.jpeg(luma))
            kept[label] = dict(file=fname, ms=round((t-trial.began)*1000))
        except (OSError, ValueError) as exc:
            kept[label] = dict(error=type(exc).__name__)
    q = sorted(x[3] for x in shifts)
    return dict(
        measured=True, decoded_pictures=len(pictures), offline_decode_errors=errors,
        reference_ms=round((ref_t-trial.began)*1000),
        quality=dict(median=round(statistics.median(q), 3), p05=round(q[int(.05*(len(q)-1))], 3)),
        steady=table, calibration=fit,
        picture_lag_vs_pitch=dict(seconds=lag_pitch[0], correlation=lag_pitch[1]),
        picture_lag_vs_sent_k=dict(seconds=lag_sent[0], correlation=lag_sent[1]),
        shift_columns=["ms", "shift_y_px", "shift_x_px", "quality"],
        shifts=[[round((t-trial.began)*1000), round(dy, 2), round(dx, 2), round(qq, 3)]
                for t, dy, dx, qq in shifts]), kept


def session(robot, identity, runtime, trial, watch, report, camera, clock=time.monotonic,
            keys=sys.stdin):
    link = None
    last = None
    loop = []
    try:
        link = VideoLink(robot.send, identity, watch, *runtime, camera)
        report["_link"] = link
        while trial.phase != "done":
            ready, _, _ = select.select([robot, keys], [], [], .003)
            now = clock()
            work = time.perf_counter()
            if keys in ready:
                keys.readline()
                if trial.phase == "check":
                    raise Stop("Stopped in Terminal")
                trial.stop(now, "Stopped in Terminal")
            if robot in ready:
                link.receive(robot.recv(65535), now)
            link.update(trial, clock())
            # Drain the decoder every loop, also before the request, so an automatic
            # stream never builds a backlog.
            camera.poll()
            loop.append(time.perf_counter()-work)
            if trial.phase != last:
                last = trial.phase
                print(f"  {trial.step}", flush=True)
    finally:
        if loop:
            loop.sort()
            report["loop_work_ms"] = dict(median=round(statistics.median(loop)*1000, 3),
                                          p95=round(loop[int(.95*(len(loop)-1))]*1000, 3),
                                          max=round(loop[-1]*1000, 3))
        if link:
            try:
                link.close()
            finally:
                report["sent"] = {str(k): v for k, v in sorted(link.sent.items())}
                report["authenticated"] = link.authenticated


def summarise(report):
    print()
    print("Result:", report.get("result"))
    print("Requested heartbeats by pitch count", report.get("sent", {}))
    first = report.get("first_picture")
    print(f"Camera requests {report.get('camera_requests')}. First picture after request {first}.")
    for p in report.get("phases", []):
        pics, beats, status = p["picture_spacing"], p["heartbeats"], p["status"]
        print(f"  {p['phase']:<10} {p['seconds']:5.1f} s  pictures {p['pictures_per_s']}/s"
              f" decoded {p['decoded_per_s']}/s"
              + (f" (gap median {pics['median_ms']} max {pics['max_ms']} ms)" if pics else "")
              + f"  heartbeats {p['heartbeats_per_s']}/s"
              + (f" (median {beats['median_ms']} p95 {beats['p95_ms']} max {beats['max_ms']} ms,"
                 f" >40/60/100 ms {beats['over_40_ms']}/{beats['over_60_ms']}/{beats['over_100_ms']})"
                 if beats else "")
              + (f"  status median {status['median_ms']} max {status['max_ms']} ms" if status else ""))
        print(f"             state {p['state']} height {p['height']} pitch {p['pitch_deg']}"
              f" (last 1 s {p['pitch_last_1s_median_deg']}) roll {p['roll_deg']} speed {p['speed_cm_s']}")
    print(f"Tilt with camera on vs RANGE {report.get('tilt_vs_range')}")
    print(f"At camera request/release {report.get('camera_edges')}")
    print(f"Pictures before any request {report.get('pictures_before_request')}; camera requests made"
          f" {report.get('camera_requests_made')}.")
    print(f"Live decoder {report.get('decoder')}. Loop work {report.get('loop_work_ms')}.")
    print(f"Raw pictures {report.get('raw')}")
    m = report.get("picture_shift") or {}
    if m.get("measured"):
        print(f"Picture shift: {m['decoded_pictures']} pictures decoded offline, quality {m['quality']}")
        for row in m["steady"]:
            print(f"  {row['phase']:<10} pitch {row['pitch_deg']:+.2f}°  shift y {row['shift_y_px']:+.2f} px"
                  f"  x {row['shift_x_px']:+.2f} px")
        print(f"  calibration {m['calibration']}")
        print(f"  picture lag vs reported pitch {m['picture_lag_vs_pitch']},"
              f" vs sent k {m['picture_lag_vs_sent_k']}")
    else:
        print(f"Picture shift not measured: {m}")
    print(f"Pictures kept {report.get('snapshots')}")
    for key, value in report["travel"].items():
        print(f"  {key} distance counter net {value['net_mm']:+.0f} mm")
    ego = report["autonomous_interaction"]
    print(f"Autonomous interaction flag {ego['at_start']} at the start, {ego['at_end']} at the end.")


def run(folder):
    os.environ.pop("BENI_DEBUG_UCP", None)
    os.environ.pop("BENI_DEBUG", None)
    print("Beni   •   Standing video check   •   Supervised test")
    print()
    print("Does Beni's camera keep streaming to the Mac while it stands under Mac pitch control?")
    print("The Mac takes a standing Beni and holds it level for 5 s with no camera, asks for the")
    print("camera only if no pictures arrive, holds level 15 s, then tilts k = 16, 4, -16, 4, 16,")
    print("-16, 4 (about 5 degrees each way, 2 s each) with the camera on, holds level, lets go.")
    print("About 40 seconds, then a few seconds measuring the pictures. Mac only. No headset.")
    print()
    print("Beni on a clear, level, hard floor, two metres free on every side, tape by each wheel.")
    print("In Pilot: Camera Manual, separate steering, low gear, default height. Stand Beni up,")
    print("let it settle level, then close Pilot fully. Keep the phone in your hand.")
    print("Join only the Mac to Beni Wi-Fi. Close Beni Look, Beni Pan and Beni Nod.")
    print("The Mac never asks Beni to stand, fold, drive, turn, jump or change height.")
    print("Return here stops: the Mac asks for level, then lets go. Fold Beni in Pilot afterwards.")
    answer = input("\nType VIDEO when Beni is standing with Pilot closed, or Return to cancel > ")
    if answer.strip().upper() != "VIDEO":
        raise Stop("Cancelled")
    address = pilot.beni_address()
    source = pilot.route_source(address, 9007)
    runtime = paired_runtime.load()
    words(runtime[1], STEPS)
    identity = paired.load_pair(pilot.PROFILE)
    watch, trial = Watch(), VideoTrial()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    raw_path = folder / f"Beni-standing-video-{stamp}.hevcraw"
    recorder = vm.RawRecorder(raw_path)
    decoder = vm.LiveDecoder(folder / f"Beni-standing-video-{stamp}-decoder.log")
    camera = Camera(recorder, decoder, runtime[1].F_MORE)
    report = dict(date=time.strftime("%Y-%m-%d %H:%M:%S %Z"), physical_result_verified=False,
                  scope="standing video check", complete=False, pitch_counts=STEPS,
                  plan=[[n, k, s] for n, k, s in PLAN], keep_alive_s=RANGE_DITHER)
    end = None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as robot:
            robot.bind((source, 0))
            robot.connect((address, 9007))
            robot.setblocking(False)
            try:
                session(robot, identity, runtime, trial, watch, report, camera)
                report["result"] = trial.reason or "sequence complete"
            except (KeyboardInterrupt, Exception) as exc:
                report["result"] = str(exc) if isinstance(exc, Stop) else type(exc).__name__
                raise
            finally:
                end = time.monotonic()
                link = report.pop("_link", None)
                report["complete"] = bool(trial.complete and not trial.reason
                                          and report.get("result") == "sequence complete")
                report["events_ms"] = trial.events
                report.update(analyse(watch, trial, False))
                report["dither_toggles"] = trial.toggles
                if link is not None:
                    report.update(video_report(watch, trial, link, camera, end))
                recorder.close()
                decoder.close()
                report["raw"] = dict(file=raw_path.name, units=recorder.units, bytes=recorder.bytes)
                if link is not None and trial.began is not None:
                    print("  Measuring the pictures. Beni has been let go.", flush=True)
                    try:
                        shift, kept = measure(raw_path, watch, trial, link, folder, stamp)
                    except Exception as exc:          # the report is still written
                        shift, kept = dict(measured=False, reason=type(exc).__name__), {}
                    report["picture_shift"], report["snapshots"] = shift, kept
                path = folder / f"Beni-standing-video-{stamp}.json"
                with open(path, "x", opener=lambda n, f: os.open(n, f, 0o600)) as out:
                    json.dump(report, out, allow_nan=False)
                summarise(report)
                print(f"Saved {path.name}. Check by sight what Beni actually did.")
    finally:
        recorder.close()
        decoder.close()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(Path(sys.argv[1]))
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (Stop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)
    finally:
        print("Fold Beni in Pilot, then rejoin normal Wi-Fi.")
