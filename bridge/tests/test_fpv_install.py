from benibridge import fpv_install as fi



def _pair(tmp_path, **override):
    import json
    data = {"identity_priv": "11" * 32, "pair_id": "22" * 16, "device_pub": "33" * 32,
            "device_name": "Beni", "address": "AA:BB"}
    data.update(override)
    path = tmp_path / "pair.json"
    path.write_text(json.dumps(data))
    return path


class _Container:
    """A fake app container: copy to stores the file, copy from returns it."""
    def __init__(self, corrupt=False):
        self.files, self.calls, self.corrupt = {}, [], corrupt

    def __call__(self, *args, seconds=15):
        self.calls.append(args)
        assert args[args.index("--domain-identifier") + 1] == fi.BUNDLE
        src, dst = args[args.index("--source") + 1], args[args.index("--destination") + 1]
        if args[2] == "to":
            self.files[dst] = open(src, "rb").read()
        else:
            body = self.files[src] + (b" " if self.corrupt else b"")
            open(dst, "wb").write(body)




def test_share_owner_copies_only_the_three_keys_and_reads_them_back(tmp_path):
    import json
    box = _Container()
    assert fi.share_owner("DEV", box, _pair(tmp_path)) is True
    copied = json.loads(box.files["Library/beni-owner-v1.json"])
    assert copied == {"identity_priv": "11" * 32, "pair_id": "22" * 16, "device_pub": "33" * 32}
    assert [c[2] for c in box.calls] == ["to", "from"]


def test_share_owner_refuses_a_bad_pairing_and_a_bad_read_back(tmp_path):
    import pytest
    with pytest.raises(ValueError):
        fi.share_owner("DEV", _Container(), _pair(tmp_path, pair_id="22" * 15))
    with pytest.raises(RuntimeError):
        fi.share_owner("DEV", _Container(corrupt=True), _pair(tmp_path))


def test_share_owner_without_a_pairing_copies_nothing(tmp_path):
    box = _Container()
    assert fi.share_owner("DEV", box, tmp_path / "missing.json") is False
    assert box.calls == []


def test_main_reports_a_missing_pairing(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(fi, "PROFILE", tmp_path / "missing.json")
    assert fi.main(["DEV"]) == 1
    assert "owner_pair" in capsys.readouterr().out
    assert fi.main([]) == 2
