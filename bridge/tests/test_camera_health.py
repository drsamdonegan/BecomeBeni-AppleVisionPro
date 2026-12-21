"""End-to-end health observation on an in-memory owner connection."""
from contextlib import nullcontext
import json
import pytest

pytest.importorskip("nebi")
from nebi.catalog.registry import CATALOG
from test_camera_path import PreviewRun
from benibridge import check_camera_health as health
from benibridge import paired


def report(stats, request_id, codes, count=None):
    msg = stats.types[health.SNAPSHOT]()
    msg.data.ret_code = 0
    msg.data.request_id = request_id
    msg.data.count = len(codes) if count is None else count
    msg.data.fault_codes.extend(codes)
    msg.data.module_ids.extend([0xf009]*len(codes))
    msg.data.instance_ids.append(123456789)
    return msg.SerializeToString()


@pytest.mark.parametrize("codes", [[], [1], [0xf0020003]])
def test_only_matched_health_reports(codes):
    stats = health.Health()
    stats.observe(health.SNAPSHOT, report(stats, 0, codes), 0.)
    stats.observe(health.SNAPSHOT, report(stats, stats.request_id, codes, count=44), 0.)
    stats.observe(health.SNAPSHOT, b"\xff", 0.)
    assert stats.snapshot is None and stats.rejected == 3
    stats.observe(health.SNAPSHOT, report(stats, stats.request_id, codes), 1.)
    assert stats.snapshot == [dict(module=0xf009, code=c) for c in codes]
    assert "123456789" not in json.dumps(stats.snapshot)
    for topic, field, value in [(health.STORAGE, "msd_active", 0),
                                (health.CAMERA, "camera_width", 3840),
                                (health.POWER, "soc", 66)]:
        msg = stats.types[topic]()
        setattr(msg.data, field, value)
        stats.observe(topic, msg.SerializeToString(), 2.)
        assert stats.ranges[field] == (value, value)


@pytest.mark.parametrize("scenario", ["ack", "missing", "unanswered"])
def test_owner_health_launch(monkeypatch, tmp_path, scenario):
    # Replay the state that previously stopped the real session at 23 ms.
    from test_pan_both import POWER_INFO
    monkeypatch.setitem(POWER_INFO, "soc", 24)
    monkeypatch.setitem(POWER_INFO, "power_bits", 1)
    t = PreviewRun(scenario)
    stats = health.Health()
    seen = []
    sample = t.device._sample
    def reply(topic, payload):
        if topic != "app/status/hms/query_active":
            return sample(topic, payload)
        kind, body = t.core.env_parse(payload)
        assert kind == "sealed"
        raw = t.device.chan.open(body, topic=t.core.aad_suffix(topic))
        query = CATALOG.get_proto_class("/status/hms/query_active").FromString(raw)
        assert query.data.request_id == stats.request_id and not query.data.filter_kind
        assert query.header.seq_num and query.data.HasField("_pad0")
        seen.append(t.now-t.status.viewer.auth_at)
        if scenario != "unanswered":
            dest = health.SNAPSHOT
            t.device._put(dest, t.core.env_sealed(t.device.chan.seal(
                report(stats, query.data.request_id, []), topic=t.core.aad_suffix(dest))))
    t.device._sample = reply
    original = paired.Viewer
    def make(*args, **kwargs):
        t.status.viewer = original(*args, **kwargs)
        return t.status.viewer
    monkeypatch.setattr(health, "Health", lambda: stats)
    monkeypatch.setattr(health.pilot, "hotspot_address", lambda: "192.168.7.1")
    monkeypatch.setattr("builtins.input", lambda *_: "HEALTH")
    monkeypatch.setattr(health.time, "monotonic", lambda: t.now)
    monkeypatch.setattr(health.time, "sleep", lambda _: None)
    t.robot.connect = t.robot.settimeout = lambda *_: None
    t.robot.recv = t.recv
    monkeypatch.setattr(paired, "Viewer", make)
    monkeypatch.setattr(paired, "load_pair", lambda *_: t.status.identity)
    monkeypatch.setattr(paired.socket, "socket", lambda *_: nullcontext(t.robot))
    assert health.run(tmp_path) == int(scenario != "ack")
    while t.outgoing:
        t.device.on_dgram(t.outgoing.pop(0))
    t.check_topics(t.status.viewer.core.ucp)
    assert len(seen) == 1 and 3 <= seen[0] < 3.1
    file, = tmp_path.iterdir()
    assert file.stat().st_mode & 0o777 == 0o600
    r = json.loads(file.read_text())
    assert r["ranges_raw"]["soc"] == [24, 24] and r["external_samples"] > 1
    assert not r["charging_samples"]
    assert r["camera_verified"] == (scenario != "missing")
    assert r["snapshot_received"] == (scenario != "unanswered")
    assert r["health_requested"] and not r["motion_authorized"] and not r["rc_hb_tx"]
    assert r["active_faults"] == (None if scenario == "unanswered" else [])
    assert "PRIVATE" not in file.read_text() and "123456789" not in file.read_text()


def test_cancel(monkeypatch, tmp_path):
    monkeypatch.setattr("builtins.input", lambda *_: "PATH")
    monkeypatch.setattr(health.pilot, "hotspot_address", lambda: pytest.fail("network"))
    assert health.run(tmp_path) == 1 and not list(tmp_path.iterdir())


def test_no_health_rights_on_other_sessions():
    t = PreviewRun("ack")
    viewer = t.status.make_viewer()
    viewer.core.state = "ready"
    viewer.core.ucp.connected = True
    with pytest.raises(RuntimeError, match="No pending"):
        viewer.core.query_active_faults()
    assert not t.sent


def test_power_source_and_charging_are_separate():
    stats = health.Health()
    for bits in (None, 0, 1, 3, 12, 13):
        msg = stats.types[health.POWER]()
        if bits is not None:
            msg.data.power_bits = bits
        stats.observe(health.POWER, msg.SerializeToString(), 1.)
    assert (stats.power_samples, stats.external_samples, stats.charging_samples) == (5, 3, 1)


@pytest.mark.parametrize("soc, flags, bits, allowed", [
    (24, 0, 1, True), (20, 0, 0, True), (19, 0, 0, False), (101, 0, 0, False),
    (24, 1, 1, False), (24, 0, None, False), (None, 0, 1, False), (24, None, 1, False)])
def test_preview_power_is_separate_from_motion(soc, flags, bits, allowed):
    monitor = health.HealthMonitor()
    motion = health.Guard()
    msg = motion.feedback.types[health.POWER]()
    for key, value in (("soc", soc), ("power_bits", bits), ("abnormal_flags", flags)):
        if value is not None:
            setattr(msg.data, key, value)
    raw = msg.SerializeToString()
    monitor.observe(health.POWER, raw, 1.)
    motion.observe(health.POWER, raw, 1.)
    assert (monitor.fault is None) == allowed
    assert motion.fault and not hasattr(monitor, "ready")
    monitor.observe(health.POWER, b"\xff", 2.)
    assert monitor.fault


def test_preview_ends_on_unlocked_status():
    from test_folded_pan import MANUAL, MODE, encode
    monitor = health.HealthMonitor()
    raw = encode(health.Guard(), MODE, dict(MANUAL, is_locked=0))
    monitor.observe(MODE, raw, 1.)
    assert "is_locked" in monitor.fault
