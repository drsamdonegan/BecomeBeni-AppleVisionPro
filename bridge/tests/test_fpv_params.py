"""Build 39: Beni's top-speed setting read and raised once, replies logged, the sampler's band, the
full-push Sport rule, samples kept per setting, and Fast-off shown on the headset."""
import pytest

from benibridge import fpv_params as fpm, fpv_speed as fs
from benibridge.fpv_replies import Replies


class Core:
    """A fake owner core: records requests, answers them as Beni would."""

    def __init__(self, values, refuse=False, silent=False):
        self.values, self.refuse, self.silent = dict(values), refuse, silent
        self.seq = 0
        self.sent = []
        self.responses, self.responses_raw, self.pending = {}, {}, {}
        self.on_plain = None


class Link:
    def __init__(self, core):
        self.core, self.ready, self.closing = core, True, False


@pytest.fixture
def fake(monkeypatch):
    from nebi.catalog.registry import CATALOG

    def request(core, path, data, topic=None):
        core.seq += 1
        req = CATALOG.get_proto_class(f"{path}_req")().data.__class__.FromString(data)
        core.sent.append((path, req.param_id, round(getattr(req, "param_value", 0.), 3)))
        if core.silent:
            return core.seq
        rsp = CATALOG.get_proto_class(f"{path}_rsp")()
        if path.endswith("query"):
            rsp.data.ret_code = 0
            rsp.data.param_id = req.param_id
            rsp.data.param_value = core.values[req.param_id]
        else:
            rsp.data.ret_code = 1 if core.refuse else 0
            if not core.refuse:
                core.values[req.param_id] = req.param_value
        core.responses_raw[core.seq] = (f"device{path}_rsp", rsp.SerializeToString())
        return core.seq

    import beni.transport.core as tc  # noqa: F401  (the pinned transport, loaded by conftest)
    monkeypatch.setattr("beni.transport.core.AppCore.request", staticmethod(request))
    return Core


def run(top, rest=True, steps=12, practice=False):
    for i in range(steps):
        top.step(i * .02, rest, practice=practice)
    return top.summary()


def test_reads_both_and_raises_only_max_speed_once_at_rest(fake):
    core = fake({1: 1.0, 2: 90.0})
    top = fpm.TopSpeed(Link(core))
    s = run(top, rest=False, steps=6)
    assert s["values"] == {"max_speed": 1.0, "max_yaw_rate": 90.0} and s["set_code"] is None
    s = run(top)
    assert s["before"] == 1.0 and s["after"] == 2.0 and s["set_code"] == 0 and s["cap"] == 2.0
    updates = [x for x in core.sent if x[0].endswith("update")]
    assert updates == [("/cmd/parameter/update", 1, 2.0)]          # max_speed only, once
    run(top)
    assert len([x for x in core.sent if x[0].endswith("update")]) == 1


@pytest.mark.parametrize("values,allow,why", [
    ({1: 2.0, 2: 90.}, True, "already 2 m/s"), ({1: 2.5, 2: 90.}, True, "already 2.5 m/s"),
    ({1: 1.0, 2: 90.}, False, "SPEEDSET=OFF"),
])
def test_never_lowers_never_exceeds_and_can_be_skipped(fake, values, allow, why):
    core = fake(values)
    s = run(fpm.TopSpeed(Link(core), allow_set=allow))
    assert why in s["outcome"] and not [x for x in core.sent if x[0].endswith("update")]


def test_a_refusal_or_silence_changes_nothing_more(fake):
    core = fake({1: 1.0, 2: 90.}, refuse=True)
    s = run(fpm.TopSpeed(Link(core)))
    assert "refused" in s["outcome"] and s["after"] is None and s["cap"] == 1.0
    core = fake({1: 1.0, 2: 90.}, silent=True)
    top = fpm.TopSpeed(Link(core))
    for i in range(200):
        top.step(i * .05, True)
    s = top.summary()
    assert "unreadable" in s["outcome"] and not [x for x in core.sent if x[0].endswith("update")]


def test_never_in_practice(fake):
    core = fake({1: 1.0, 2: 90.})
    s = run(fpm.TopSpeed(Link(core)), practice=True)
    assert s["outcome"] == "practice" and core.sent == []


def test_replies_log_return_codes_without_taking_them():
    from nebi.catalog.registry import CATALOG
    core = Core({})
    seen = []
    core.on_plain = lambda t, r: seen.append(t)
    log = Replies(Link(core), clock=lambda: 5.)
    rsp = CATALOG.get_proto_class("/cmd/speaker/play_rsp")()
    rsp.data.ret_code = 3
    core.on_plain("device/cmd/speaker/play_rsp", rsp.SerializeToString())
    core.on_plain("device/status/robot/status", b"")
    assert seen == ["device/cmd/speaker/play_rsp", "device/status/robot/status"]
    assert log.log == [[5., "speaker/play_rsp", {"ret_code": 3, "meaning": "duplicate suppressed"}]]


def test_the_sampler_accepts_a_wandering_hand():
    s = fs.Samples()
    t, ch0 = 0., 980
    for i in range(60):
        ch0 = 980 + (20 if i % 3 else -25)          # 955..1000: real hands are never still
        s.command(t, ch0, 10, 2)
        t += .02
        s.row(t, 100.)
    assert len(s.got[(2, 1000)]) > 20
    s2 = fs.Samples()
    for i in range(60):
        s2.command(i*.02, 600 if i % 2 else 900, 0, 2)  # a 300-count swing is not steady
        s2.row(i*.02, 90.)
    assert not s2.got


def test_full_push_alone_shows_sport_gives_nothing(tmp_path):
    s = fs.Samples()
    s.got[(2, 1000)] = [101.] * 20                   # 21 December: Standard 96 at 1000
    summary = fs.save(tmp_path, s, cap=1.0)
    assert summary["sport_ignored"] and summary["beni_max_speed"] == 1.0
    assert fs.tables(fs.load(tmp_path))[2]
    legacy = fs.Samples()
    legacy.got[(2, 1000)] = [101.] * 20               # before the setting was ever read
    assert not fs.save(tmp_path / "old", legacy)["sport_ignored"]
    s.got[(2, 1000)] = [180.] * 20
    assert not fs.save(tmp_path / "b", s, cap=2.0)["sport_ignored"]


def test_samples_are_kept_per_top_speed_setting(tmp_path):
    old = fs.Samples()
    old.got[(2, 1000)] = [100.] * 20
    fs.save(tmp_path, old, cap=1.0)
    assert fs.tables(fs.load(tmp_path), 1.0)[2]                    # ignored under 1.0 m/s
    assert not fs.tables(fs.load(tmp_path), 2.0)[2]                # nothing yet under 2.0 m/s
    new = fs.Samples()
    new.got[(2, 1000)] = [190.] * 20
    fs.save(tmp_path, new, cap=2.0)
    data = fs.load(tmp_path)
    assert data["last_cap"] == 2.0 and not fs.tables(data)[2]      # the next run starts fresh
