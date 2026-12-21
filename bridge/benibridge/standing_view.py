"""Headset view: the standing follow, plus Beni's live camera picture in Beni Nod.

The follow is standing_follow's, unchanged: the same control law, phases, takeover, Watch and
every stop. This module only adds pictures. Beni's paired preview (about 60 HEVC pictures/s,
already flowing without any request) is decoded in a separate worker process, which turns the
newest picture into a colour 384x288 JPEG at most 30 times a second. Each JPEG goes to Beni Nod
on the 47818 session in Beni Pan LIVE's authenticated bpv1 fragments, preceded by one bpt1 tag:

    bpt1 | u32 picture number | i32 camera-up pitch, hundredths of a degree | u32 Mac send ms
         | u16 picture focal length, tenths of a pixel at 384x288 | u8 flags (1 = no picture)
         | HMAC-SHA256(key, session id + all of the above)

The pitch is the camera pitch when the picture was taken: Beni's status pitch interpolated at
(picture arrival - VIDEO_LAG), relative to Beni's level pitch during the centre phase, camera up
positive. Beni Nod places the picture on a panel fixed in the room and pitches that panel by the
tag, so the scene stays still while Beni's body catches up with the head. If Beni sends no
picture for 1 s, a tag with flag 1 tells Beni Nod to dim the panel.

Nothing here can stop or delay the follow. Video work is a non-blocking poll; any error turns
the picture off and is reported. No camera request is ever sent.
"""
from __future__ import annotations

import bisect
import gc
import hmac
import re
import signal
import statistics
import struct
import sys
import time
from pathlib import Path

from . import standing_follow as follow, video_measure as vm
from .standing_follow import FOLLOW_STEPS, Runner, StandingLink, Stop

VIDEO_LAG = .21               # s, picture behind Beni's status pitch at the Mac, 17:46 run
FOCAL = 213.4                 # px at 384x288, 17:46 run (3.72 px per degree at the centre)
LAG_RANGE = (0., .6)
FOCAL_RANGE = (150., 300.)
NO_PICTURE = 1.0              # s without a picture from Beni before Beni Nod is told
NOTICE_EVERY = .5             # s between repeated no-picture notices
STALL = .040                  # s, a loop gap longer than this is reported
PICTURE_PHASES = ("center", "follow", "end")
TAG = struct.Struct(">4sIiIHB")
FLAG_NO_PICTURE = 1
FRAGMENT = struct.Struct(">4sIHH")
CHUNK = 1100


def parse(answer):
    """HEADVIEW [LONG] [lead] [gain] [lag s] [focal px] -> (long, lead, gain, lag, focal)."""
    words = answer.strip().upper().split()
    if not words or words[0] != "HEADVIEW":
        raise Stop("Cancelled")
    rest = words[1:]
    long = bool(rest) and rest[0] == "LONG"
    numbers = rest[1:] if long else rest
    if len(numbers) > 4:
        raise Stop("Type HEADVIEW, then up to four numbers: prediction, gain, picture lag, focal")
    _, lead, gain = follow.parse(" ".join(["HEADNOD"] + numbers[:2]))
    lag, focal = VIDEO_LAG, FOCAL
    try:
        extra = [float(w) for w in numbers[2:]]
    except ValueError:
        raise Stop("Cancelled") from None
    if extra:
        lag = extra[0]
        if not LAG_RANGE[0] <= lag <= LAG_RANGE[1]:
            raise Stop("Picture lag must be 0 to 0.6 seconds")
    if len(extra) > 1:
        focal = extra[1]
        if not FOCAL_RANGE[0] <= focal <= FOCAL_RANGE[1]:
            raise Stop("Focal length must be 150 to 300 pixels")
    return long, lead, gain, lag, focal


class Pitch:
    """Beni's status pitch history from the Watch rows, read incrementally."""

    def __init__(self, watch):
        self.watch = watch
        self.read = 0
        self.times, self.values = [], []
        self.center = []

    def update(self):
        rows = self.watch.rows
        while self.read < len(rows):
            row = rows[self.read]
            self.read += 1
            if row[5] is None:
                continue
            self.times.append(row[0])
            self.values.append(row[5]/10)
            if row[1] == "center":
                self.center.append(row[5]/10)

    @property
    def level(self):
        return statistics.median(self.center) if self.center else None

    def at(self, t):
        if not self.times:
            return None
        i = bisect.bisect_left(self.times, t)
        if i <= 0:
            return self.values[0]
        if i >= len(self.times):
            return self.values[-1]
        t0, t1 = self.times[i-1], self.times[i]
        v0, v1 = self.values[i-1], self.values[i]
        return v1 if t1 <= t0 else v0 + (v1-v0)*(t-t0)/(t1-t0)

    def camera_up(self, arrived, lag):
        """Hundredths of a degree, camera up positive, relative to the centre-phase level."""
        level, pitch = self.level, self.at(arrived - lag)
        if level is None or pitch is None:
            return 0
        return max(-9000, min(9000, -round((pitch - level)*100)))


class Sender:
    """Newest picture only: one tag, then the bpv1 fragments. Never blocks, never queues."""

    def __init__(self, handset, focal):
        self.handset = handset
        self.focal = round(focal*10)
        # Picture numbers keep rising across segments: the app takes only numbers above the
        # last it saw, so a new segment starting again from 1 showed nothing (live run of 21
        # December: 0 pictures after an automatic resume).
        self.number = getattr(handset, "picture_number", 0)
        self.counts = dict(pictures=0, notices=0, dropped_busy=0, dropped_size=0)
        self.sent_at = []             # Mac send time of each picture
        self.bytes = []
        self.ages = []                # ms from Beni picture arrival to send
        self.tags = []                # camera-up hundredths of each picture

    def _sign(self, packet):
        sid = self.handset.sid.encode("ascii")
        return packet + hmac.digest(self.handset.key, sid + packet, "sha256")

    def tag(self, number, up, now, flags=0):
        ms = int(now*1000) & 0xFFFFFFFF
        return self._sign(TAG.pack(b"bpt1", number, up, ms, self.focal, flags))

    def send(self, sock, jpeg, arrived, up, now):
        if not 0 < len(jpeg) <= 48*CHUNK:
            self.counts["dropped_size"] += 1
            return False
        self.number += 1
        try:
            self.handset.picture_number = self.number
        except AttributeError:
            pass
        count = (len(jpeg)+CHUNK-1)//CHUNK
        packets = [self.tag(self.number, up, now)]
        for index in range(count):
            packets.append(self._sign(FRAGMENT.pack(b"bpv1", self.number, index, count)
                                      + jpeg[index*CHUNK:(index+1)*CHUNK]))
        try:
            for packet in packets:
                sock.sendto(packet, self.handset.peer)
        except (BlockingIOError, InterruptedError):
            self.counts["dropped_busy"] += 1
            return False
        self.counts["pictures"] += 1
        self.sent_at.append(now)
        self.bytes.append(len(jpeg))
        self.ages.append(round((now-arrived)*1000, 1))
        self.tags.append(up)
        return True

    def notice(self, sock, now):
        try:
            sock.sendto(self.tag(self.number, 0, now, FLAG_NO_PICTURE), self.handset.peer)
            self.counts["notices"] += 1
        except (BlockingIOError, InterruptedError):
            pass


class ViewLink(StandingLink):
    """StandingLink unchanged, plus Beni's camera segments joined into pictures."""

    def __init__(self, send, identity, watch, transport, media, video):
        super().__init__(send, identity, watch, transport, media, FOLLOW_STEPS)
        self.video = video
        more = media.F_MORE

        def receive(stream, data, flags=None):
            if self.ready and stream == 1 and data and flags is not None:
                video.segment(data, flags & more, self.received)
        self.core.ucp.on_media = receive


class Video:
    """Joins Beni's segments, feeds the decoder worker. Any failure turns pictures off."""

    def __init__(self, decoder_factory, clock=time.monotonic):
        self.factory = decoder_factory
        self.clock = clock
        self.decoder = None
        self.units = vm.Units(1)
        self.arrivals = []            # Mac arrival of each complete picture from Beni
        self.failed = None

    def start(self):
        if self.decoder is None and self.failed is None:
            try:
                self.decoder = self.factory()
            except Exception as exc:
                self.fail(exc)

    def fail(self, exc):
        self.failed = self.failed or f"{type(exc).__name__}: {exc}"[:200]
        if self.decoder is not None:
            try:
                self.decoder.close()
            except Exception:
                pass
        self.decoder = None

    def segment(self, data, more, arrived):
        try:
            done = self.units.add(data, 1 if more else 0, arrived)
            if done is None:
                return
            first, unit = done
            self.arrivals.append(arrived)
            if self.decoder is not None:
                self.decoder.feed(arrived, unit)
        except Exception as exc:
            self.fail(exc)

    def newest(self):
        """(arrival, JPEG) of a new picture since the last call, or None."""
        if self.decoder is None:
            return None
        try:
            self.decoder.poll()
            picture, self.decoder.newest = self.decoder.newest, None
            return picture
        except Exception as exc:
            self.fail(exc)
            return None

    def close(self):
        if self.decoder is not None:
            try:
                self.decoder.close()
            except Exception:
                pass


class ViewRunner(Runner):
    """Runner unchanged for the follow. After each step: the newest picture, if any."""

    def __init__(self, handset, trial, watch, sock, make_link, video, lag, focal,
                 clock=time.monotonic):
        super().__init__(handset, trial, watch, make_link)
        self.sock = sock
        self.video = video
        self.lag = lag
        self.pitch = Pitch(watch)
        self.sender = Sender(handset, focal)
        self.clock = clock
        self.last_step = None
        self.stalls = []              # [Mac time, gap ms, phase]
        self.work = []                # seconds of video work per step
        self.errors = []
        self.notice_at = 0.
        self.started = None
        self.feedback = []            # [Mac time, shown count, newest shown] from Beni Nod

    def head(self, data, peer, now):
        if self._feedback(data, peer, now):
            return
        super().head(data, peer, now)

    def _feedback(self, data, peer, now):
        """Beni Nod's 'nview <shown> <newest>' report. Anything else goes to the Headset."""
        handset = self.handset
        if handset.peer is None or peer != handset.peer or not 32 < len(data) <= 220:
            return False
        body = data[:-32]
        if not body.startswith(b"pan1 ") or b" nview " not in body:
            return False
        if not hmac.compare_digest(data, handset.sign(body)):
            return False
        parts = body.decode("ascii", "replace").split(" ")
        num = r"[0-9]{1,10}"
        if (len(parts) in (5, 9) and parts[1] == handset.sid and parts[2] == "nview"
                and all(re.fullmatch(num, x) for x in parts[3:5])):
            entry = [round(now, 3), int(parts[3]), int(parts[4])]
            # BecomeBeni 31+: pictures received whole, pose challenges seen, the longest link tick
            # gap (ms) and how it joined the Mac.
            if (len(parts) == 9 and all(re.fullmatch(num, x) for x in parts[5:8])
                    and re.fullmatch(r"[a-z-]{1,8}", parts[8])):
                entry += [int(parts[5]), int(parts[6]), int(parts[7]), parts[8]]
            self.feedback.append(entry)
        return True

    def step(self, now):
        packet = super().step(now)
        if self.last_step is not None and now - self.last_step > STALL:
            self.stalls.append([round(now, 3), round((now-self.last_step)*1000, 1), self.trial.phase])
        self.last_step = now
        work = time.perf_counter()
        try:
            self._pictures(now)
        except Exception as exc:              # pictures never stop the follow
            if len(self.errors) < 20:
                self.errors.append([round(now, 3), f"{type(exc).__name__}: {exc}"[:200]])
            self.video.fail(exc)
        self.work.append(time.perf_counter() - work)
        return packet

    def _pictures(self, now):
        self.video.start()
        self.pitch.update()
        picture = self.video.newest()
        if self.handset.peer is None or self.trial.phase not in PICTURE_PHASES:
            return
        if self.started is None:
            self.started = now
        if picture is not None:
            arrived, jpeg = picture
            up = self.pitch.camera_up(arrived, self.lag)
            self.sender.send(self.sock, jpeg, arrived, up, now)
        last = self.video.arrivals[-1] if self.video.arrivals else self.started
        if now - max(last, self.started) >= NO_PICTURE and now >= self.notice_at:
            self.notice_at = now + NOTICE_EVERY
            self.sender.notice(self.sock, now)

    def close(self):
        try:
            super().close()
        finally:
            self.video.close()


def rate(times, start, end):
    inside = [t for t in times if start <= t < end]
    return round(len(inside)/(end-start), 1) if end > start else None


def spread(values):
    if not values:
        return None
    s = sorted(values)
    return dict(median=s[len(s)//2], p95=s[int(.95*(len(s)-1))], max=s[-1], count=len(s))


class View:
    """Hooks for standing_follow.run."""
    title = "Headset view"
    scope = "headset standing view"
    question = ("\nType HEADVIEW when Beni is standing with Pilot closed, or Return to cancel"
                " (HEADVIEW 0.15 1 0.21 213 sets prediction, gain, picture lag and focal) > ")

    def __init__(self, folder):
        self.folder = folder
        self.lag, self.focal = VIDEO_LAG, FOCAL
        self.stamp = time.strftime("%Y%m%d-%H%M%S")
        self.video = None
        self.gc_pauses = []

    def banner(self):
        print("Beni Nod shows Beni's camera on a panel fixed in the room, so a head turn is seen")
        print("at once and the picture settles as Beni tilts after it. Pictures never stop Beni.")

    def parse(self, answer):
        long, lead, gain, self.lag, self.focal = parse(answer)
        return long, lead, gain

    def settings(self):
        return f"Picture lag {self.lag} s, focal {self.focal} px."

    def link(self, send, identity, watch, runtime):
        return ViewLink(send, identity, watch, *runtime, self.video)

    def runner(self, handset, trial, watch, sock, make_link):
        log = self.folder / f"Beni-headview-{self.stamp}-decoder.log"
        self.video = Video(lambda: vm.LiveDecoder(log, jpeg=True))
        self._watch_gc()
        return ViewRunner(handset, trial, watch, sock, make_link, self.video, self.lag, self.focal)

    def _watch_gc(self):
        """Collections are the likeliest cause of a long loop gap: freeze setup objects, time the rest."""
        gc.collect()
        gc.freeze()
        started = {}

        def callback(phase, info):
            if phase == "start":
                started["t"] = time.perf_counter()
            elif "t" in started:
                took = (time.perf_counter() - started.pop("t"))*1000
                if took >= 5 or info.get("generation") == 2:
                    self.gc_pauses.append([round(time.monotonic(), 3), info.get("generation"),
                                           round(took, 1)])
        gc.callbacks.append(callback)

    def report(self, runner, watch, trial):
        sender, video = runner.sender, runner.video
        start = runner.started
        end = time.monotonic()
        decoder = video.decoder
        counts = dict(decoder.counts) if decoder is not None else {}
        events = list(decoder.events) if decoder is not None else []
        origin = trial.began if getattr(trial, "began", None) is not None else start
        rel = (lambda t: round((t-origin)*1000)) if origin is not None else (lambda t: None)
        work = sorted(runner.work)
        return dict(view=dict(
            picture_lag_s=self.lag, focal_px=self.focal,
            level_pitch_deg=runner.pitch.level,
            pictures_from_beni_per_s=rate(video.arrivals, start, end) if start else None,
            pictures_decoded_per_s=(rate(decoder.decoded_at, start, end)
                                    if start and decoder is not None else None),
            pictures_sent_per_s=rate(sender.sent_at, start, end) if start else None,
            sender=sender.counts,
            jpeg_bytes=spread(sender.bytes),
            picture_age_at_send_ms=spread(sender.ages),
            tag_camera_up_hundredths=(dict(min=min(sender.tags), max=max(sender.tags))
                                      if sender.tags else None),
            decoder=counts, decoder_events=[[rel(t), text] for t, text in events],
            video_failed=video.failed, errors=runner.errors,
            loop_gaps_over_40ms=[[rel(t), gap, phase] for t, gap, phase in runner.stalls],
            video_work_ms=(dict(median=round(work[len(work)//2]*1000, 3),
                                p95=round(work[int(.95*(len(work)-1))]*1000, 3),
                                max=round(work[-1]*1000, 3)) if work else None),
            gc_pauses=[[rel(t), generation, ms] for t, generation, ms in self.gc_pauses],
            headset=self._headset(runner, rel)))

    def _headset(self, runner, rel):
        fb = runner.feedback
        if not fb:
            return dict(reports=0)
        shown = [b[1]-a[1] for a, b in zip(fb, fb[1:])]
        span = fb[-1][0] - fb[0][0]
        out = dict(reports=len(fb), pictures_shown=fb[-1][1],
                   shown_per_s=round((fb[-1][1]-fb[0][1])/span, 1) if span > 0 else None,
                   newest_shown=fb[-1][2], last_report_ms=rel(fb[-1][0]),
                   sent_not_shown=runner.sender.number - fb[-1][2], intervals=len(shown))
        rich = [e for e in fb if len(e) >= 7]
        if rich:
            out.update(
                pictures_received=rich[-1][3],
                received_per_s=(round((rich[-1][3]-rich[0][3])/(rich[-1][0]-rich[0][0]), 1)
                                if rich[-1][0] > rich[0][0] else None),
                pose_challenges_seen=rich[-1][4],
                longest_tick_gap_ms=max(e[5] for e in rich),
                tick_gaps_over_100_ms=[[rel(e[0]), e[5]] for e in rich if e[5] > 100][:50],
                joined_via=rich[-1][6])
        return out

    def summary(self, report):
        v = report.get("view") or {}
        print(f"Pictures: from Beni {v.get('pictures_from_beni_per_s')}/s, decoded"
              f" {v.get('pictures_decoded_per_s')}/s, sent {v.get('pictures_sent_per_s')}/s"
              f" {v.get('sender')}. JPEG bytes {v.get('jpeg_bytes')}.")
        print(f"Picture age at send {v.get('picture_age_at_send_ms')} ms. Camera-up tags"
              f" {v.get('tag_camera_up_hundredths')} hundredths. Level {v.get('level_pitch_deg')}°.")
        print(f"Decoder {v.get('decoder')} {v.get('decoder_events')}. Video failed {v.get('video_failed')}.")
        print(f"Loop gaps over 40 ms {v.get('loop_gaps_over_40ms')}. Video work {v.get('video_work_ms')}."
              f" GC pauses {v.get('gc_pauses')}.")
        print(f"Beni Nod reported {v.get('headset')}.")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        folder = Path(sys.argv[1])
        follow.run(folder, View(folder))
    except (KeyboardInterrupt, EOFError):
        print("Stopped.")
    except (Stop, follow.HeadsetStop, ValueError, OSError) as exc:
        print("Stopped.", exc)
    except Exception as exc:
        print("Stopped on an unexpected problem.", type(exc).__name__)
    finally:
        print("Fold Beni in Pilot, then rejoin normal Wi-Fi.")
