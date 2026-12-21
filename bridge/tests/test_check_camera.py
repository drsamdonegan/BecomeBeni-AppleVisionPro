"""Exercise the offline launcher with a local video fixture and no robot."""
import subprocess
import sys

import pytest

from benibridge import check_camera


@pytest.mark.parametrize("line", [
    "Camera | Owner session authenticated. Waiting for camera frames.",
    "Camera | Stream status ready=0.",
    "Camera | Live video response code=1.",
    "Camera | Video segments=500 bytes=23334 pictures=30 keyframes=1 other segments=15.",
    "First picture decoded at 1280x720.",
])
def test_camera_diagnostic_preserves_only_known_status(line):
    assert check_camera.diagnostic(line) == line
    assert check_camera.diagnostic(line + " private detail") is None


def test_offline_checker_uses_only_paired_source_and_verifies_decoded_sample(clip, monkeypatch, tmp_path):
    pytest.importorskip("av")
    run = subprocess.Popen
    result = tmp_path / "result.txt"
    script = """
import sys, asyncio
from benibridge.robot_link.preview import check_preview, PreviewLink
child = '''
from pathlib import Path
import sys
from benibridge import h265
for picture, _ in h265.access_units(h265.split_nals(Path(sys.argv[1]).read_bytes())):
    sys.stdout.buffer.write(len(picture).to_bytes(4, "big") + picture)
'''
print('Camera | unknown text')
print('Camera | Requested temporary live video.')
asyncio.run(check_preview(PreviewLink([sys.executable, '-c', child, sys.argv[1]])))
"""

    def simulate(command, **kw):
        assert command[2:] == ["-m", "benibridge.server", "--link", "paired",
                               "--robot-ip", "192.168.7.1", "--pair-file", str(check_camera.PROFILE),
                               "--request-video", "--check-preview"]
        return run([sys.executable, "-u", "-c", script, str(clip)], **kw)
    monkeypatch.setattr(subprocess, "Popen", simulate)
    assert check_camera.check("192.168.7.1", result)
    text = result.read_text()
    assert "Requested temporary live video." in text and "unknown text" not in text
    assert "Decoded 30 frames at 640x480" in text and "Passed." in text
    assert "192.168." not in text and str(clip) not in text


def test_closed_source_never_passes(monkeypatch, tmp_path):
    result = tmp_path / "result.txt"
    run = subprocess.Popen
    monkeypatch.setattr(subprocess, "Popen", lambda command, **kw: run(
        [sys.executable, "-c", "print('Camera source stalled. private detail')"], **kw))
    assert not check_camera.check("192.168.7.1", result)
    assert "No verified sample." in result.read_text()
    assert "private detail" not in result.read_text()
