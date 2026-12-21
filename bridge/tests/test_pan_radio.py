"""In-memory radio comparison and unprivileged shell timer tests. No real interface changes."""
from contextlib import contextmanager
import select
import subprocess
import sys
import time

import pytest
from test_pan_probe import Timing
from benibridge.awdl_pause import SCRIPT, TemporaryPause
from benibridge.check_pan_radio import RadioProbe, Stop, verify
from benibridge import check_pan_link


class FakePause:
    def __init__(self, run, length):
        self.run = run
        self.length = length
        self.requested = False
        self.restored = None

    def up(self):
        return not self.requested or self.run.now-self.at >= self.length

    def pause(self):
        assert not self.requested
        assert self.run.status.viewer.was_ready
        self.requested = True
        self.at = self.run.now

    @contextmanager
    def ready(self):
        try:
            yield
        finally:
            self.restored = True if self.requested else None


class RadioRun(Timing):
    time_limit = 87
    probe_type = RadioProbe

    def __init__(self, length=10):
        super().__init__()
        self.check.helper = FakePause(self, length)
        self.report["motion_authorized"] = False

    def sendto(self, data, peer):
        if self.scenario == "cancel_pause" and 70 < self.now < 71:
            from test_folded_pan import packet
            self.pending.append(packet("stop"))
            return
        super().sendto(data, peer)

    def trial(self, monkeypatch, scenario):
        try:
            with self.check.prepare(self.status):
                self.run(monkeypatch, scenario)
        finally:
            self.check.finish(self.head, self.report)
        return self.report


def test_radio_measures_only_verified_windows(monkeypatch):
    t = RadioRun()
    report = t.trial(monkeypatch, "steady")
    assert report["complete"] and report["rc_hb_tx"] == 0
    r = report["radio"]
    assert r["result"] == "measured" and r["restored"]
    assert [v for _, v in r["transitions_ms"]] == ["up", "down", "up"]
    assert [w["scored_ms"] for w in r["windows"].values()] == [7800]*3
    assert r["windows"]["paused"]["awdl"]["up"] == 0


def test_early_reactivation_does_not_retry_or_pass(monkeypatch):
    report = RadioRun(4).trial(monkeypatch, "steady")
    assert not report["complete"] and report["radio"]["result"] == "inconclusive"
    assert not report["radio"]["windows"]["paused"]["awdl"]["verified"]


def test_cancel_before_or_during_pause(monkeypatch):
    for reason, attempted in [("inactive",False), ("cancel_pause",True)]:
        t = RadioRun()
        with pytest.raises(Stop):
            t.trial(monkeypatch, reason)
        assert t.report["radio"]["requested"] is attempted
        assert bool(t.report["radio"]["restored"]) == attempted
        assert t.report["radio"]["result"] == "inconclusive"


def test_no_admin_without_confirmation(monkeypatch, tmp_path):
    monkeypatch.setattr(check_pan_link, "load_key", lambda: b"k"*32)
    monkeypatch.setattr("builtins.input", lambda _: "RATE")
    monkeypatch.setattr(TemporaryPause, "ready", lambda *_: pytest.fail("admin"))
    check_pan_link.main(tmp_path, status_factory=lambda _: pytest.fail("status"), probe=RadioProbe())
    assert not list(tmp_path.iterdir())


def test_reject_missing_samples():
    assert not verify([], 0, 8, False)["verified"]
    assert not verify([(0, False), (1, False)], 0, 1, False)["verified"]


# Replace every interface operation with a local shell function. Do not invoke sudo.
FAKE = """
state=UP
fake_interface() {
    if [ "$#" -eq 1 ]; then
        echo "awdl0: flags=0<$state,TEST>"
    else
        echo "$2"
        case "$2" in
          down) state=DOWN ;;
          up) state=UP ;;
        esac
    fi
}
"""


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS /bin/sh timeout semantics")
@pytest.mark.parametrize("action", ["cancel", "eof", "timer", "signal", "invalid"])
def test_fixed_script_restores_once(action):
    script = FAKE + SCRIPT.replace("/sbin/ifconfig", "fake_interface").replace("-t 10 ", "-t 1 ")
    assert "/sbin/" not in script and "sudo" not in script
    with subprocess.Popen(["/bin/sh", "-c", script], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, bufsize=0) as worker:
        def line():
            assert select.select([worker.stdout], [], [], 3)[0]
            return worker.stdout.readline().strip()
        assert line() == b"ready"
        if action in ("cancel", "invalid"):
            if action == "invalid":
                worker.stdin.write(b"anything\n")
            worker.stdin.close()
            assert worker.wait(timeout=2) == (0 if action == "cancel" else 3)
            assert worker.stdout.read() == b""
            return
        start = time.monotonic()
        worker.stdin.write(b"pause\n")
        assert line() == b"down"
        if action == "eof":
            worker.stdin.close()
        elif action == "signal":
            worker.terminate()
        assert line() == b"up"
        if action == "timer":
            assert time.monotonic()-start >= .9
        assert line() == b"restored"
        worker.wait(timeout=2)
        assert worker.stdout.read() == b""
