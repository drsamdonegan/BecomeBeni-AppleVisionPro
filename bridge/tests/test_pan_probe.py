from types import SimpleNamespace
import pytest
from test_pan_both import Both
from test_folded_pan import KEY, PEER, packet
from benibridge.check_pan_probe import LinkProbe, ProbePeer, Stop, joint_gaps
from benibridge.check_pan_rate import RateProbe, block_stats


class Timing(Both):
    probe_type = LinkProbe

    def __init__(self):
        super().__init__()
        self.head = ProbePeer(KEY)
        self.check = self.probe_type()
        self.check.clock = SimpleNamespace(receive_from=lambda sock: (
            sock.pending.pop(0), round((sock.now-.001)*1e9), round(sock.now*1e9), PEER))
        self.count = 0

    def sendto(self, data, peer):
        _, _, _, index, token, phase = data[:-32].decode().split()
        if phase in ("probeDone","halt"):
            self.endpoint = phase
            return
        if self.now < 56:
            assert not self.sent
        if 57 < self.now < 57.31:
            return
        self.count += 1
        angle = "wait" if self.count == 1 else "0"
        reason = "inactive" if self.scenario == "inactive" and self.now > 53 else "ok"
        self.pending.append(packet(f"pose {index} {token} p{angle}"))
        gap = 340 if self.now >= 57.31 else 30
        if reason != "ok" or self.count % 15 == 0:
            self.pending.append(packet(f"meter {reason} {index} {self.count} {gap} 25 0 3"))


def test_passive_comparison(monkeypatch):
    t = Timing()
    r = t.run(monkeypatch, "steady")
    t.check.finish(t.head,r)
    assert r["complete"] and t.endpoint == "probeDone"
    assert r["probe"]["max_headset_ask_gap_ms"] == 340
    assert r["probe"]["phases"]["with_status"]["worst_age_ms"] > 300
    assert r["probe"]["phases"]["headset_only"]["worst_age_ms"] < 75
    assert r["encoder"]["result"] == "no sensor batches"


def test_signed_stop_before_robot(monkeypatch):
    t = Timing()
    with pytest.raises(Stop,match="inactive"):
        t.run(monkeypatch,"inactive")
    t.check.finish(t.head,t.report)
    assert t.report["probe"]["stop_reason"] == "inactive"
    assert not t.sent and not t.report["complete"]


class RateRun(Timing):
    time_limit = 79
    probe_type = RateProbe

    def __init__(self):
        super().__init__()
        self.report["motion_authorized"] = False

    def sendto(self, data, peer):
        if self.scenario == "stop_rate" and 66 < self.now < 67:
            self.pending.append(packet("stop"))
            return
        # Repeated blackouts independent of the request rate.
        if self.scenario == "periodic" and self.now > 58 and self.now % .524 < .108:
            return
        super().sendto(data, peer)


def test_missing_final_meter_separate_from_missing_angles(monkeypatch):
    t = Timing()
    report = t.run(monkeypatch, "steady")
    t.head.meters = [m for m in t.head.meters if m[0] < t.now-2.6]
    t.check.finish(t.head, report)
    assert report["headset_complete"] and not report["complete"]
    assert report["probe"]["link_coverage_complete"]
    assert not report["probe"]["headset_summaries_complete"]
    assert report["probe"]["last_summary_age_ms"] > 2600


def test_regular_gaps_measured_independently_of_overlap():
    assert joint_gaps([])["median_spacing_ms"] is None
    gaps = [dict(end_ms=end, gap_ms=107, pose_over_75_ms=overlap)
            for end, overlap in [(410, 22), (934, 0), (1459, 33)]]
    assert joint_gaps(gaps) == dict(count=3, overlapping=2, overlap_ms=55,
                                  median_gap_ms=107, median_spacing_ms=524.5,
                                  spacing_range_ms=[524, 525])


@pytest.mark.parametrize("scenario", ["steady", "periodic"])
def test_rate_changes_only_headset_spacing(monkeypatch, scenario):
    t = RateRun()
    report = t.run(monkeypatch, scenario)
    t.check.finish(t.head, report)
    r = report["rate_comparison"]
    assert r["result"] == "measured"
    assert t.endpoint == "probeDone" and report["rc_hb_tx"] == 0
    assert [b["target_interval_ms"] for b in r["blocks"]] == [25, 12.5, 12.5, 25]
    assert [round(b["request_hz"]) for b in r["blocks"]] == [37, 67, 67, 37]
    for label in ("standard", "faster"):
        assert r[label]["scored_ms"] == 9600
        if scenario == "periodic":
            assert r[label]["stale_ms_75"] > 400
            assert r[label]["blocks_with_one_second_fresh"] == 0
        else:
            assert r[label]["stale_ms_75"] == 0
            assert r[label]["blocks_with_one_second_fresh"] == 2


def test_rate_stop_keeps_only_complete_blocks(monkeypatch):
    t = RateRun()
    with pytest.raises(Stop, match="Stopped by headset"):
        t.run(monkeypatch, "stop_rate")
    t.check.finish(t.head, t.report)
    assert not t.report["complete"]
    result = t.report["rate_comparison"]
    assert len(result["blocks"]) == 1 and result["result"] == "incomplete"


def test_blocks_include_silence_and_clip_across_boundary():
    timing = SimpleNamespace(replies=[], asks=[])
    b = block_stats(timing, 0, 5, .025)
    assert b["stale_ms_75"] == 4800 and b["longest_fresh_ms"] == 0
    timing.replies = [(.18,.19,False),(.27,.28,False),(5,5.01,False)]
    b = block_stats(timing, 0, 5, .025)
    assert b["accepted"] == 1 and b["stale_ms_75"] == 4680
    assert b["longest_fresh_ms"] == 65


def test_rate_uses_distinct_confirmation_word(monkeypatch, tmp_path):
    from benibridge import check_pan_link as link
    monkeypatch.setattr(link, "load_key", lambda: KEY)
    monkeypatch.setattr("builtins.input", lambda _: "TIME")
    monkeypatch.setattr(link.pilot, "route_source", lambda *_: pytest.fail("no socket"))
    link.main(tmp_path, status_factory=lambda _: pytest.fail("no robot"), probe=RateProbe())
    assert not list(tmp_path.iterdir())
