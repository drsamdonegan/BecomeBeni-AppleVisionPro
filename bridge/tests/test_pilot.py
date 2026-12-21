import subprocess
from unittest.mock import MagicMock

import pytest

from benibridge import pilot


def test_device_filter(monkeypatch, capsys):
    def listing(cmd, **kwargs):
        assert cmd == [str(pilot.CAPTURE), "--list"]
        return subprocess.CompletedProcess(cmd, 0, stderr="Info\na\tmuxed\tPhone\nb\tvideo\tHDMI\n")
    monkeypatch.setattr(pilot.subprocess, "run", listing)
    assert pilot.devices() == [("b", "video", "HDMI")]
    assert capsys.readouterr().out == "Info\n"


@pytest.mark.parametrize("address", ["", "192.168.1.2"])
@pytest.mark.parametrize("source", ["C", "G"])
def test_explicit_selection_only(monkeypatch, capsys, source, address):
    listings = iter(["phone\tmuxed\tiPhone\n", "phone\tmuxed\tiPhone\ncard\tvideo\tHDMI\n"])

    def listing(cmd, **kwargs):
        assert source == "C", "Gateway selection must not enumerate cameras"
        return subprocess.CompletedProcess(cmd, 0, stderr=next(listings))

    answers = iter(["c", "1", "", "1", address] if source == "C" else ["G", address])
    monkeypatch.setattr(pilot.subprocess, "run", listing)
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    socket = MagicMock()
    socket.return_value.__enter__.return_value.getsockname.return_value = ("192.168.1.1", 1234)
    monkeypatch.setattr(pilot.socket, "socket", socket)
    launches = []
    monkeypatch.setattr(pilot.server, "main", launches.append)
    pilot.main()
    args = ["--link", "gateway"] if source == "G" else ["--link", "capture", "--capture-device", "card"]
    assert launches == [args + (["--headset-ip", address] if address else ["--check-preview"])]
    assert socket.call_count == int(bool(address))
    output = capsys.readouterr().out
    assert "Mondo 1.0.134" in output and "UVC" in output and "Beni is Alive" in output
    assert "iPhone (muxed)" not in output
    if source == "C":
        assert "No eligible video inputs" in output


def test_missing_capture_helper_can_switch_to_gateway(monkeypatch, capsys):
    def missing():
        raise FileNotFoundError()

    monkeypatch.setattr(pilot, "devices", missing)
    answers = iter(["C", "g", ""])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    launches = []
    monkeypatch.setattr(pilot.server, "main", launches.append)
    pilot.main()
    assert launches == [["--link", "gateway", "--check-preview"]]
    assert "swift build" in capsys.readouterr().out


def test_quit_without_opening_anything(monkeypatch):
    monkeypatch.setattr(pilot, "devices", lambda: pytest.fail("unexpected device discovery"))
    answers = iter(["", "0", "q"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    monkeypatch.setattr(pilot.server, "main", lambda _: pytest.fail("unexpected capture"))
    pilot.main()


@pytest.mark.parametrize("address", ["8.8.8.8", "0.0.0.0", "::1", "203.0.113.12", "hostname"])
def test_reject_non_lan_address(address):
    with pytest.raises(ValueError):
        pilot.server.private_ipv4(address)


def test_paired_local_check_does_not_open_phone_or_pair_again(tmp_path, monkeypatch):
    profile = tmp_path / "pair.json"
    profile.touch(mode=0o600)
    monkeypatch.setattr(pilot, "PROFILE", profile)
    monkeypatch.setattr(pilot, "devices", lambda: pytest.fail("unexpected device discovery"))
    answers = iter(["P", "192.168.1.9", ""])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    launches = []
    monkeypatch.setattr(pilot.server, "main", launches.append)
    pilot.main()
    assert launches == [["--link", "paired", "--robot-ip", "192.168.1.9",
                         "--pair-file", str(profile), "--request-video", "--check-preview"]]


def test_paired_missing_profile_returns_to_menu(tmp_path, monkeypatch):
    monkeypatch.setattr(pilot, "PROFILE", tmp_path / "missing.json")
    answers = iter(["p", "q"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    monkeypatch.setattr(pilot.server, "main", lambda _: pytest.fail("unexpected connection"))
    pilot.main()


def test_hotspot_uses_different_interface_for_headset(tmp_path, monkeypatch, capsys):
    profile = tmp_path / "pair.json"
    profile.touch(mode=0o600)
    monkeypatch.setattr(pilot, "PROFILE", profile)
    routes = {("192.168.7.1", 9007): "192.168.7.102", ("10.0.0.3", 47800): "10.0.0.2"}
    monkeypatch.setattr(pilot, "route_source", lambda ip, port: routes[ip, port])
    answers = iter(["p", "", "10.0.0.3"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    launches = []
    monkeypatch.setattr(pilot.server, "main", launches.append)
    pilot.main()
    assert launches == [["--link", "paired", "--robot-ip", "192.168.7.1", "--pair-file",
                         str(profile), "--request-video", "--headset-ip", "10.0.0.3"]]
    assert "enter Mac address 10.0.0.2" in capsys.readouterr().out


@pytest.mark.parametrize("ip", ["192.168.7.1", "192.168.7.19", "127.0.0.1", "10.0.0.3"])
def test_hotspot_rejects_unusable_headset_address(tmp_path, monkeypatch, ip):
    profile = tmp_path / "pair.json"
    profile.touch(mode=0o600)
    monkeypatch.setattr(pilot, "PROFILE", profile)
    monkeypatch.setattr(pilot, "route_source", lambda *_: "192.168.7.19")
    monkeypatch.setattr(pilot.server, "main", lambda _: pytest.fail("unexpected camera session"))
    answers = iter(["p", "", ip])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    with pytest.raises(ValueError):
        pilot.main()


def test_headset_and_mac_share_hotspot(tmp_path, monkeypatch, capsys):
    profile = tmp_path / "pair.json"
    profile.touch(mode=0o600)
    monkeypatch.setattr(pilot, "PROFILE", profile)
    monkeypatch.setattr(pilot, "route_source", lambda *_: "192.168.7.19")
    answers = iter(["p", "", "192.168.7.25"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    launches = []
    monkeypatch.setattr(pilot.server, "main", launches.append)
    pilot.main()
    assert launches[0][-2:] == ["--headset-ip", "192.168.7.25"]
    assert "192.168.7.19 alone" in capsys.readouterr().out


@pytest.mark.parametrize("local", ["10.0.0.2", "192.168.7.1", "192.168.8.2"])
def test_hotspot_never_starts_on_unrelated_route(tmp_path, monkeypatch, local):
    profile = tmp_path / "pair.json"
    profile.touch(mode=0o600)
    monkeypatch.setattr(pilot, "PROFILE", profile)
    monkeypatch.setattr(pilot, "route_source", lambda *_: local)
    monkeypatch.setattr(pilot.server, "main", lambda _: pytest.fail("unexpected connection"))
    answers = iter(["p", ""])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    with pytest.raises(ValueError, match="No direct route"):
        pilot.main()
