from types import SimpleNamespace

from benibridge import fpv_install as fi


def fake_run(outputs):
    def run(cmd, **kw):
        return SimpleNamespace(stdout=outputs.get(cmd[0], ""), returncode=0)
    return run


def test_mac_hosts_lists_the_local_name_and_private_ipv4_only():
    ifconfig = """lo0: flags
\tinet 127.0.0.1 netmask 0xff000000
en0: flags
\tinet 192.168.1.123 netmask 0xffffff00 broadcast 192.168.1.255
utun3: flags
\tinet 100.64.1.2 netmask 0xff
en5: flags
\tinet 192.168.7.19 netmask 0xffffff00
\tinet6 fe80::1%en0 prefixlen 64
"""
    hosts = fi.mac_hosts(run=fake_run({"scutil": "My-Mac\n", "ifconfig": ifconfig}))
    assert hosts == ["My-Mac.local", "192.168.1.123", "192.168.7.19"]


def test_mac_hosts_refuses_an_odd_host_name():
    hosts = fi.mac_hosts(run=fake_run({"scutil": "bad name;rm\n", "ifconfig": ""}))
    assert hosts == []


def test_share_hosts_copies_one_file_into_beni_fpv_only():
    calls = []

    def device(*args, seconds=15):
        calls.append(args)
        src = args[args.index("--source") + 1]
        calls.append(open(src).read())
    assert fi.share_hosts("DEV", device, hosts=["Mac.local", "192.168.1.123"]) == ["Mac.local", "192.168.1.123"]
    args, text = calls
    assert args[:3] == ("device", "copy", "to")
    assert args[args.index("--domain-identifier") + 1] == fi.BUNDLE
    assert args[args.index("--destination") + 1] == "Library/beni-mac-hosts.txt"
    assert text == "Mac.local\n192.168.1.123\n"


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
