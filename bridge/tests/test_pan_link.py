"""Headset timing checks using only signed, in-memory datagrams."""
import json
import pytest

from benibridge.check_pan_link import LinkCheck
from benibridge.pan_trial import Headset, POSE_LIMIT, Stop
from benibridge.pan_timing import PoseTiming

SID = "12345678-1234-4567-abcd-1234567890ab"
PEER = ("192.168.7.2", 33333)


def paired():
    h = Headset(b"012345678912", tracking=True, smooth=True)
    h.read(h.sign(f"pan1 {SID} hello".encode()), PEER, 0)
    return h


def answer(h, t, extra=False):
    h.ask("smooth15", t, extra=extra)
    return h.sign(f"pan1 {SID} pose {h.index} {h.pending[h.index][0]} s17".encode())


def test_expired_before_first_turn_explains_stop_despite_fast_typical_reply():
    h = paired()
    for i in range(8):
        t = i*.025
        assert h.read(answer(h,t), PEER, t+.009) == (t,17)
    for i in range(8,13):
        answer(h, i*.025)
    r = h.timing.report(.321, POSE_LIMIT)
    assert r["over_limit_intervals"] == 1
    assert r["final_angle_age_ms"] == 146 and r["median_rtt_ms"] == 9
    assert r["max_request_gap_ms"] == 25
    assert r["accepted_angles"] == 8


def test_sub_expiry_gap_overlaps_shorter_motion_limits():
    h = paired()
    h.read(answer(h, 0), PEER, .008)
    h.read(answer(h, .050), PEER, .1403)
    h.read(answer(h, .125), PEER, .150)
    r = h.timing.report(.190, POSE_LIMIT)
    assert r["over_limit_intervals"] == 0
    # The middle reply was already too old for the 75 ms check when received.
    assert r["freshness_75_ms"] == dict(gaps=1, stale_ms=75., longest_fresh_ms=67.)
    assert r["freshness_110_ms"] == dict(gaps=1, stale_ms=30.3, longest_fresh_ms=102.)


def test_age_budget_counts_only_after_first_receipt_and_includes_final_hold():
    h = paired()
    h.read(answer(h, .0), PEER, .090)
    r = h.timing.report(.140, POSE_LIMIT)
    assert r["freshness_75_ms"] == dict(gaps=1, stale_ms=50., longest_fresh_ms=0.)
    assert r["freshness_110_ms"] == dict(gaps=1, stale_ms=30., longest_fresh_ms=20.)


def test_extra_challenge_cannot_validate_a_stale_answer_or_replay():
    h = paired()
    h.read(answer(h,0), PEER, .009)
    first = answer(h,.025)
    extra = answer(h,.064,True)
    assert h.read(first, PEER, .126) is None
    assert h.read(extra, PEER, .127) == (.064,17)
    assert h.read(extra, PEER, .128) is None
    assert h.read(answer(h,.150), PEER, .159) == (.150,17)
    r = h.timing.report(.17, POSE_LIMIT)
    assert r["expired_or_unknown"] == r["superseded"] == 1
    assert r["extra_replies"] == 1 and r["over_limit_intervals"] == 0
    assert h.timing.report(.17, POSE_LIMIT, True)["over_limit_intervals"] == 1
    assert SID not in json.dumps(r) and "s17" not in json.dumps(r)


def test_probe_only_between_regular_requests_when_stale():
    check = LinkCheck()
    assert check.due(0) == "regular"
    check.pose(0,0)
    assert check.due(.013) is None
    assert check.due(.026) == "regular"
    assert check.due(.039) is None
    assert check.due(.052) == "regular"
    assert check.due(.066) == "extra"
    assert check.due(.070) is None
    assert check.due(.078) == "regular"
    check.pose(.066,0)
    assert check.due(.091) is None
    assert check.due(.250) == "regular"


def test_link_check_continues_measuring_short_gaps_but_reports_disconnect():
    check = LinkCheck()
    assert check.prompt(0) == "smoothWait"
    check.pose(0.,0)
    assert check.prompt(.2) == "smoothCenter"
    with pytest.raises(Stop, match="interrupted"):
        check.prompt(.501)
    with pytest.raises(Stop, match="disarmed"):
        check.pose(.55,None)


def test_no_pose_never_fabricates_success():
    stats = PoseTiming().report(5, POSE_LIMIT)
    assert stats["accepted_angles"] == 0 and "max_angle_age_ms" not in stats


def test_report_excludes_pose_history_and_secret(tmp_path, monkeypatch):
    from benibridge import check_pan_link as link
    from unittest.mock import MagicMock
    monkeypatch.setattr(link, "load_key", lambda: b"b"*32)
    monkeypatch.setattr(link.pilot, "route_source", lambda *a: "192.168.7.19")
    monkeypatch.setattr(link, "ReverseCue", MagicMock())
    monkeypatch.setattr(link.socket, "socket", MagicMock())
    monkeypatch.setattr("builtins.input", lambda _: "LINK")
    def fake(sock, handset, cue, check, report, *, status):
        assert status is None
        report.update(actual={"accepted_angles":0}, complete=False)
    monkeypatch.setattr(link, "session", fake)
    link.main(tmp_path)
    p, = tmp_path.iterdir()
    assert p.stat().st_mode & 0o077 == 0
    assert json.loads(p.read_text()) == dict(scope="headset timing only", robot_session=False,
                                           motion_authorized=False, actual={"accepted_angles":0},
                                           complete=False)
