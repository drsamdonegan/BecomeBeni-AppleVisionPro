"""No display, network, camera or paired identity is used in these tests."""
import asyncio
import sys
from pathlib import Path

import pytest

from benibridge import monitor, wire
from benibridge.robot_link.base import VideoFrame
from benibridge.robot_link.preview import PreviewLink


def fake_player(monkeypatch, tmp_path, code):
    script = tmp_path / "monitor"
    script.write_text(f"#!{sys.executable}\nimport sys\n" + code)
    script.chmod(0o700)
    monkeypatch.setattr(monitor, "MONITOR", script)


def test_player_reads_framed_input_and_closes_source(tmp_path, monkeypatch):
    class Source:
        closed = False

        async def connect(self):
            pass

        async def video_frames(self):
            yield VideoFrame(b"data", True)
            yield VideoFrame(b"abc", False)

        async def close(self):
            self.closed = True

    source = Source()
    fake_player(monkeypatch, tmp_path, """
assert sys.argv[1:] == ["--check"]
assert sys.stdin.buffer.read() == bytes.fromhex("00000004") + b"data" + bytes.fromhex("00000003") + b"abc"
""")
    asyncio.run(monitor.display(source, check=True))
    assert source.closed


def test_monitor_window_closure_stops_producer_even_while_waiting(tmp_path, monkeypatch):
    fake_player(monkeypatch, tmp_path, "import time; time.sleep(0.1)")
    link = PreviewLink([sys.executable, "-c", "import time; time.sleep(15)"])

    async def close():
        await asyncio.wait_for(monitor.display(link), 4)
        assert link.state() == wire.LINK_DISCONNECTED
        assert link._process is None

    asyncio.run(close())


def test_monitor_cancel_before_connection(tmp_path, monkeypatch):
    monkeypatch.setattr(monitor, "MONITOR", Path(sys.executable))
    profile = tmp_path / "test.json"
    profile.touch()
    monkeypatch.setattr(monitor.pilot, "PROFILE", profile)
    monkeypatch.setattr(monitor, "verify", lambda *_: None)
    monkeypatch.setattr("builtins.input", lambda _: (_ for _ in ()).throw(EOFError()))
    monkeypatch.setattr(monitor.pilot, "hotspot_address", lambda: pytest.fail("unexpected connection"))
    with pytest.raises(EOFError):
        monitor.main()
