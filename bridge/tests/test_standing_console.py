"""The one-window console: any number of SIT, STAND and TURN runs, each logged on its own."""
from benibridge import standing_console as con, standing_posture as posture


def test_words():
    assert con.choose("sit") == ("posture", "SIT") and con.choose(" Stand ") == ("posture", "STAND")
    assert con.choose("turn") == ("turn", 2) and con.choose("TURN  1") == ("turn", 1)
    assert con.choose("turn 2") == ("turn", 2) and con.choose("hold") == ("hold", 2)
    assert con.choose("drive") == ("drive", None)
    assert con.choose("headdrive leash=1.5") == ("headdrive", "HEADDRIVE LEASH=1.5")
    assert con.choose("") is None and con.choose("quit") is None
    assert con.choose("TURN 3") is False and con.choose("FOLD") is False


def test_loops_through_runs_and_logs_each_one(tmp_path):
    answers = iter(["STAND", "nonsense", "TURN 1", "SIT", "TURN", ""])
    calls = []

    def fake_posture(folder, goal):
        calls.append(("posture", goal))
        print(f"posture {goal} done")
        if goal == "SIT":
            raise posture.Stop("Beni is not standing")

    def fake_turn(folder, channel):
        calls.append(("turn", channel))
        if channel == 1:
            raise KeyboardInterrupt
        print("turned")
    runs = con.console(tmp_path, read=lambda prompt: next(answers),
                       runners=dict(posture=fake_posture, turn=fake_turn))
    assert runs == 4
    assert calls == [("posture", "STAND"), ("turn", 1), ("posture", "SIT"), ("turn", 2)]
    log = (tmp_path / "last-run.txt").read_text()
    assert log.startswith("Run 4: TURN") and "turned" in log and log.endswith("RUN ENDED\n")
    assert "posture" not in log                       # each run starts a fresh log


def test_a_failing_run_returns_to_the_prompt(tmp_path, capsys):
    answers = iter(["SIT", "QUIT"])

    def broken(folder, goal):
        raise RuntimeError("boom")
    assert con.console(tmp_path, read=lambda p: next(answers), runners=dict(posture=broken)) == 1
    assert "unexpected problem. RuntimeError" in capsys.readouterr().out
    assert (tmp_path / "last-run.txt").read_text().endswith("RUN ENDED\n")


def test_ctrl_c_or_end_of_input_at_the_prompt_closes(tmp_path):
    def interrupt(prompt):
        raise KeyboardInterrupt
    assert con.console(tmp_path, read=interrupt) == 0

    def eof(prompt):
        raise EOFError
    assert con.console(tmp_path, read=eof) == 0


def test_runs_take_the_typed_word_without_asking_again(monkeypatch, tmp_path):
    from benibridge import standing_turn as turn

    def no_input(*a):
        raise AssertionError("asked again")
    monkeypatch.setattr("builtins.input", no_input)
    monkeypatch.setattr(posture.pilot, "beni_address", lambda *a: (_ for _ in ()).throw(OSError("no Beni")))
    monkeypatch.setattr(turn.pilot, "beni_address", lambda *a: (_ for _ in ()).throw(OSError("no Beni")))
    for kind, arg in (("posture", "STAND"), ("turn", 1)):
        con.run_one(kind, arg, tmp_path)               # stops at the network, never at input()


def test_headset_words_pass_the_typed_line_through(tmp_path, monkeypatch):
    assert con.choose("headlook slew=4") == ("headset", "HEADLOOK SLEW=4")
    assert con.choose("HEADVIEW") == ("headset", "HEADVIEW") and con.choose("headnod 0.1 0.8")[0] == "headset"
    got = []
    monkeypatch.setattr(con.follow, "run", lambda folder, view, answer: got.append((type(view).__name__, answer)))
    for line in ("HEADLOOK SLEW=4", "HEADVIEW", "HEADNOD 0.1 0.8"):
        con.headset_run(tmp_path, line)
    assert got == [("LookView", "HEADLOOK SLEW=4"), ("View", "HEADVIEW"), ("NoneType", "HEADNOD 0.1 0.8")]


def test_follow_run_uses_the_line_given_without_asking(monkeypatch, tmp_path):
    from benibridge import standing_follow as follow, standing_look as look

    def no_input(*a):
        raise AssertionError("asked again")
    monkeypatch.setattr("builtins.input", no_input)
    monkeypatch.setattr(follow.pilot, "beni_address", lambda *a: (_ for _ in ()).throw(OSError("no Beni")))
    for view, line in ((None, "HEADNOD"), (look.LookView(tmp_path), "HEADLOOK")):
        try:
            follow.run(tmp_path, view, line)
        except OSError as exc:
            assert "no Beni" in str(exc)
