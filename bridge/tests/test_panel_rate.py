from types import SimpleNamespace

import pytest

from benibridge.check_panel_rate import PanelRate, panel_block
from benibridge.pan_timing import PoseTiming
from benibridge.pan_trial import Stop
from test_folded_pan import KEY
from test_pan_view import Panel


def test_scoring_uses_source_not_receipt_and_counts_edge_silence():
    monitor = SimpleNamespace(times=[.29, .4, .5, 5.], sources=[.28, .39, .44, 4.95],
                              submissions=[(.28, 100), (.39, 150), (.44, 200), (5., 99)])
    result = panel_block(monitor, PoseTiming(), 0., 20)
    assert result["receipts"] == 2 and result["jpeg_bytes"] == 350
    assert result["p95_source_to_receipt_ms"] == 60.
    assert result["max_receipt_silence_ms"] == 4500
    # The earlier receipt covers .30-.40, then .40-.50 and .50-.59.
    assert result["confirmed_source_over_150_ms"] == 4410
    assert result["head_over_75_ms"] == 4700


def test_empty_window():
    monitor = SimpleNamespace(times=[], sources=[], submissions=[])
    result = panel_block(monitor, PoseTiming(), 5., 30)
    assert result["p95_source_to_receipt_ms"] is None
    assert result["confirmed_source_over_150_ms"] == result["max_receipt_silence_ms"] == 4700


def comparison():
    t = Panel()
    t.report["motion_authorized"] = False
    t.check = PanelRate()
    t.head = t.check.make_peer(KEY)
    return t


def test_switches_only_in_middle_and_rejects_flat_rate(monkeypatch):
    t = comparison()
    original = t.check.forward
    observed = []
    def forward(sock, peer, status, now):
        original(sock, peer, status, now)
        elapsed = now-t.check.countdown if t.check.countdown is not None else 0
        expected = 33_333_334 if 5 <= elapsed < 10 else 50_000_000
        assert status.video.period_ns == expected
        if not observed or observed[-1] != expected:
            observed.append(expected)
    monkeypatch.setattr(t.check, "forward", forward)
    t.exercise(monkeypatch, "ack")
    assert observed == [50_000_000, 33_333_334, 50_000_000]
    assert t.report["complete"]
    assert t.report["panel_rate"]["result"] == "insufficient rate separation"
    assert [b["target_fps"] for b in t.report["panel_rate"]["blocks"]] == [20,30,20]


@pytest.mark.parametrize("scenario", ["cancel", "freeze", "unseen", "lost"])
def test_stops_are_incomplete(monkeypatch, scenario):
    t = comparison()
    with pytest.raises(Stop):
        t.exercise(monkeypatch, scenario)
    assert t.report["panel_rate"]["result"] == "incomplete"
    assert t.endpoint == "halt"
