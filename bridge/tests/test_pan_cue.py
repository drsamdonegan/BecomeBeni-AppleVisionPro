from types import SimpleNamespace
from unittest.mock import Mock

from benibridge.pan_cue import LeftCue, ReverseCue, banner


def test_output_only_in_countdown_and_no_repeated_voice(capsys):
    trial = SimpleNamespace(phase="center", deadline=None, sides=[], ending=False,
                            direction=0, yaw=0, paused=False)
    cue = LeftCue()
    cue.screen = True
    cue.voice = Mock()
    cue.update(trial, 1)
    cue.voice.stdin.write.assert_not_called()
    assert not capsys.readouterr().out
    trial.phase, trial.deadline = "tracking", 17
    cue.update(trial, 2)
    trial.yaw = -39
    cue.update(trial, 2.2)
    text = capsys.readouterr().out
    assert "TURN LEFT" in text and "-3.9°" in text
    trial.phase, trial.direction, trial.sides = "left", -1, [-1]
    cue.update(trial, 3)
    assert not capsys.readouterr().out
    trial.phase, trial.direction = "observe", 0
    cue.update(trial, 3.1)
    assert not cue.visible
    trial.phase = "tracking"
    cue.update(trial, 4)
    assert "TURN LEFT" not in capsys.readouterr().out
    cue.voice.stdin.write.assert_called_once_with(b"Left six degrees. Hold.\n")


def test_paused_or_expired_cue_never_requests_turn(capsys):
    trial = SimpleNamespace(phase="tracking", deadline=17, sides=[], ending=False,
                            direction=0, yaw=130, paused=True)
    cue = LeftCue()
    cue.screen = True
    cue.voice = Mock()
    cue.update(trial, 3)
    text = capsys.readouterr().out
    assert "FACE FORWARD" in text and "TURN LEFT" not in text
    trial.paused = False
    cue.update(trial, 17)
    cue.voice.stdin.write.assert_not_called()
    assert not cue.visible


def test_voice_failure_leaves_mac_countdown_available(capsys):
    trial = SimpleNamespace(phase="tracking", deadline=17, sides=[], ending=False,
                            direction=0, yaw=-40, paused=False)
    cue = LeftCue()
    cue.screen = True
    cue.voice = Mock()
    cue.voice.stdin.write.side_effect = BrokenPipeError()
    cue.update(trial, 4)
    assert banner(13, -40, False) in capsys.readouterr().out


def test_reverse_cues_advance_once_each_and_skip_active_output(monkeypatch, capsys):
    monkeypatch.setattr("benibridge.pan_cue.sys.platform", "test")
    trial = SimpleNamespace(phase="tracking", stage="right", deadline=17,
                            sides=[], ending=False, direction=0, yaw=0, paused=False)
    with ReverseCue() as cues:
        for cue in cues.cues.values():
            cue.screen = True
            cue.voice = Mock()
        for i, stage in enumerate(("right", "center", "left")):
            trial.stage = stage
            cues.update(trial, 2+i)
            cues.update(trial, 2.1+i)
            cues.current.voice.stdin.write.assert_called_once()
            assert ("FACE FORWARD" if stage == "center" else "TURN "+stage.upper()) in capsys.readouterr().out
            trial.direction = 1
            cues.update(trial, 2.4+i)
            assert not capsys.readouterr().out
            trial.direction = 0
