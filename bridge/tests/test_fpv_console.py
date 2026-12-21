"""The one BecomeBeni window and the base-key provisioning for the BecomeBeni app."""
import os
from pathlib import Path

from benibridge import fpv_install, standing_console as sc


def test_return_starts_fpv_and_only_the_fpv_words_are_taken():
    assert sc.fpv_choose("") == ("fpv", "FPV")
    assert sc.fpv_choose(" fpv ")[0] == "fpv"
    assert sc.fpv_choose("practice")[0] == "practice"
    assert sc.fpv_choose("stand") == ("posture", "STAND")
    assert sc.fpv_choose("SIT") == ("posture", "SIT")
    assert sc.fpv_choose("calibrate") == ("calibrate", None)
    assert sc.fpv_choose("quit") is None
    for word in ("TURN", "TURN 1", "DRIVE", "HEADLOOK", "FORWARD", "HOLD"):
        assert sc.fpv_choose(word) is False


def test_the_fpv_window_runs_each_word_and_closes_on_quit(tmp_path):
    ran = []
    runners = {k: (lambda kind: lambda folder, arg: ran.append((kind, arg)))(k)
               for k in ("fpv", "practice", "posture", "calibrate")}
    answers = iter(["", "PRACTICE", "TURN", "STAND", "QUIT"])
    runs = sc.fpv_console(tmp_path, read=lambda prompt: next(answers), runners=runners)
    assert runs == 3
    assert ran == [("fpv", "FPV"), ("practice", "PRACTICE"), ("posture", "STAND")]
    assert (tmp_path / "last-run.txt").read_text().endswith("RUN ENDED\n")


def test_provisioning_copies_the_base_key_into_beni_fpv_only_and_reads_it_back(tmp_path):
    key = tmp_path / "Pair" / "beni-pan-pair-v1.bin"
    calls, store = [], {}

    def device(*args, seconds):
        calls.append(args)
        i = args.index("--domain-identifier")
        assert args[i + 1] == __import__("benibridge.fpv_install").fpv_install.BUNDLE
        src, dst = args[args.index("--source") + 1], args[args.index("--destination") + 1]
        if args[2] == "to":
            store[dst] = Path(src).read_bytes()
        else:
            Path(dst).write_bytes(store[src])

    fpv_install.provision("HEADSET", device=device, path=key, owner=tmp_path / "no-pair.json")
    # the key (written, read back), then this Mac's addresses
    assert len(calls) == 3 and store["Library/beni-pan-pair-v1.bin"] == key.read_bytes()
    assert "Library/beni-mac-hosts.txt" in store
    assert os.stat(key).st_mode & 0o077 == 0


class Ended:
    def __init__(self, ended):
        self.ended = ended


def test_practice_stopped_in_the_headset_starts_again_until_return_here(tmp_path):
    ends = iter(["Stopped by headset", "Stopped by headset", "Stopped in Terminal"])
    ran = []

    def practice(folder, arg):
        ran.append(arg)
        return Ended(next(ends))
    answers = iter(["PRACTICE", "QUIT"])
    runs = sc.fpv_console(tmp_path, read=lambda prompt: next(answers),
                          runners={"practice": practice, "fpv": lambda f, a: ran.append("FPV!")})
    assert ran == ["PRACTICE", "PRACTICE", "PRACTICE"] and runs == 3   # 2 restarts, then Return


def test_a_real_fpv_run_never_restarts_by_itself(tmp_path):
    ran = []
    answers = iter(["", "QUIT"])
    runs = sc.fpv_console(tmp_path, read=lambda prompt: next(answers),
                          runners={"fpv": lambda f, a: ran.append(a) or Ended("Stopped by headset")})
    assert ran == ["FPV"] and runs == 1


def test_a_practice_that_failed_to_start_does_not_loop(tmp_path):
    ran = []
    answers = iter(["PRACTICE", "QUIT"])

    def broken(folder, arg):
        ran.append(arg)
        raise OSError("port busy")
    runs = sc.fpv_console(tmp_path, read=lambda prompt: next(answers), runners={"practice": broken})
    assert ran == ["PRACTICE"] and runs == 1


def test_the_headset_s_practice_button_chooses_practice_only_when_signed_and_fresh():
    import hmac
    import io
    import socket
    key = bytes(range(32))
    req = sc.PracticeRequests(key, port=0)
    port = req.sock.getsockname()[1]
    nonce = "ab" * 16

    def packet(n, k=key, word=b"practice"):
        body = b"pan2 " + word + b" " + n.encode()
        return body + hmac.digest(k, body, "sha256")
    assert req.accepts(packet(nonce))
    assert not req.accepts(packet(nonce))                         # a replay
    assert not req.accepts(packet("cd" * 16, k=bytes(32)))        # the wrong key
    assert not req.accepts(packet("ef" * 16, word=b"fpvreal"))    # never anything but practice
    assert not req.accepts(packet("12" * 16)[:-1] + b"x")
    # the prompt returns PRACTICE when the button's packet arrives, and frees the port
    req = sc.PracticeRequests(key, port=0)
    port = req.sock.getsockname()[1]
    family = req.sock.family
    out = socket.socket(family, socket.SOCK_DGRAM)
    out.sendto(packet("34" * 16), ("::1" if family == socket.AF_INET6 else "127.0.0.1", port))
    r, w = os.pipe()
    with os.fdopen(r) as quiet:
        assert sc.read_or_headset("> ", req, stdin=quiet) == "PRACTICE"
    os.close(w)
    out.close()
    assert req.sock is None


def test_a_typed_word_still_works_while_the_button_is_listening():
    import io
    req = sc.PracticeRequests(bytes(range(32)), port=0)
    r, w = os.pipe()
    os.write(w, b"stand\n")
    with os.fdopen(r) as typed:
        assert sc.read_or_headset("> ", req, stdin=typed) == "stand"
    os.close(w)
    assert req.sock is None
