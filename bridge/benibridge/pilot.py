"""Mac launcher for a paired Beni, external capture card or local gateway."""
from __future__ import annotations

import ipaddress
import socket
import subprocess
from pathlib import Path

from . import server
from .robot_link.preview import CAPTURE

PROFILE = Path.home() / ".config" / "beni-fpv" / "pair.json"
BENI_HOTSPOT = "192.168.7.1"
HOTSPOT_NETWORK = ipaddress.IPv4Network("192.168.7.0/24")


def route_source(address: str, port: int) -> str:
    """Ask the OS which local interface it would use. No packet is transmitted."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((address, port))
        return sock.getsockname()[0]


def hotspot_address() -> str:
    source = ipaddress.IPv4Address(route_source(BENI_HOTSPOT, 9007))
    if source not in HOTSPOT_NETWORK or str(source) == BENI_HOTSPOT:
        raise ValueError("No direct route to Beni's hotspot. Connect the Mac to Beni's Wi-Fi "
                         "or enter Beni's address on a shared network. No session started.")
    print(f"Mac address on the camera network is {source}.")
    return BENI_HOTSPOT


LAST_ADDRESS = Path.home() / "Library" / "Application Support" / "Beni" / "beni-address.txt"


def on_hotspot(route=route_source) -> bool:
    """The Mac has an address on Beni's own network (192.168.7.x, not Beni's)."""
    try:
        source = ipaddress.IPv4Address(route(BENI_HOTSPOT, 9007))
    except (OSError, ValueError):
        return False
    return source in HOTSPOT_NETWORK and str(source) != BENI_HOTSPOT


def remembered(path=None):
    try:
        text = (path or LAST_ADDRESS).read_text().strip()
        ipaddress.IPv4Address(text)
        return text
    except (OSError, ValueError):
        return None


def remember(address, path=None):
    """The last LAN address Beni answered on (never the hotspot address)."""
    if address == BENI_HOTSPOT:
        return
    path = path or LAST_ADDRESS
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(address + "\n")
    except OSError:
        pass


def sweep(timeout=2.5) -> list[str]:
    """Beni's address on the local networks: nebi's discovery with its /24 sweep for 9007, no
    Bluetooth. Only called with no session of ours open (its UCP probe takes a free robot)."""
    import asyncio
    try:
        from nebi.network.discovery import discover_robots
        found = asyncio.run(discover_robots(include_ble=False, deep_lan_scan=True, timeout=timeout))
    except Exception:
        return []
    return [r.host for r in found if r.reachable_ip and r.host]


def beni_address(failures=0, route=route_source, find=sweep, path=None) -> str:
    """Where to find Beni: its hotspot (192.168.7.1) when the Mac is on that network, else the
    last LAN address it answered on, else (or after three failed tries there) a sweep of the
    local /24 for 9007. failures: tries in a row that found no Beni at the last answer."""
    if on_hotspot(route):
        return BENI_HOTSPOT
    last = remembered(path)
    if last and failures < 3:
        return last
    for host in find():
        if host != BENI_HOTSPOT or on_hotspot(route):
            remember(host, path)
            return host
    if last:
        return last
    raise ValueError("Beni not found: join the Mac to Beni's Wi-Fi or to the network Beni is on.")


def devices() -> list[tuple[str, str, str]]:
    result = subprocess.run([str(CAPTURE), "--list"], text=True, capture_output=True,
                            timeout=12, check=True)
    rows = []
    for line in result.stderr.splitlines():
        fields = line.split("\t", 2)
        if len(fields) != 3:
            print(line)
        elif fields[0] and fields[1] == "video":
            rows.append((fields[0], fields[1], fields[2]))
    return rows


def choose_source() -> list[str] | None:
    print("P  Paired Beni (request temporary live video only, close Pilot first)")
    print("C  Compatible external USB capture card (UVC)")
    print("G  Existing Beni is Alive gateway on this Mac (port 8770)")
    sources = None
    while True:
        prompt = "C for capture" if sources is None else "Input number, Return to refresh"
        choice = input(f"P for paired Beni, {prompt}, G for gateway or Q to quit > ").strip().lower()
        if choice == "q":
            return None
        if choice == "g":
            return ["--link", "gateway"]
        if choice == "p":
            if not PROFILE.is_file():
                print("No confirmed Mac pairing. See the one-time pairing instructions in README.md.")
                continue
            robot = input(f"Beni's shared-network IPv4 address, or Return for its hotspot ({BENI_HOTSPOT}) > ").strip()
            if not robot:
                robot = hotspot_address()
            return ["--link", "paired", "--robot-ip", robot, "--pair-file", str(PROFILE), "--request-video"]
        if sources is None:
            if choice != "c":
                continue
            print("Select the external capture card. A mirrored display includes notifications.")
        elif choice.isdecimal() and 1 <= int(choice) <= len(sources):
            return ["--link", "capture", "--capture-device", sources[int(choice) - 1][0]]
        elif choice:
            continue
        try:
            sources = devices()
        except FileNotFoundError:
            print("Build the capture helper with swift build -c release --package-path bridge/capture")
            sources = None
            continue
        if sources:
            for index, (_, kind, name) in enumerate(sources, 1):
                print(f"  {index}. {name} ({kind})")
        else:
            print("No eligible video inputs. Connect a compatible UVC capture card.")


def main() -> None:
    print("Beni Pilot preview   •   Video only   •   Ctrl-C stops preview")
    print("Mondo 1.0.134 repeatedly exited during USB iPhone screen capture in testing. "
          "This launcher excludes muxed inputs.")
    print("Keep Beni stationary. This bridge sends no movement commands and makes no recording.")
    print("Use a trusted Wi-Fi network. The video is unencrypted.")
    args = choose_source()
    if args is None:
        return
    robot = args[args.index("--robot-ip") + 1] if "--robot-ip" in args else None
    if robot == BENI_HOTSPOT:
        print("For headset viewing, check the Vision Pro's current address after joining Beni Wi-Fi. "
              "Using a separate network requires a second connection on this Mac.")
    ip = input("Vision Pro Wi-Fi IPv4 address, or Return for a 30-frame Mac-only check > ").strip()
    if ip:
        # Select a route without sending anything. No DNS lookup or discovery of nearby devices.
        ip = str(server.private_ipv4(ip))
        source = route_source(ip, server.DEFAULT_PORT)
        if robot:
            if ip in (source, robot) or ipaddress.IPv4Address(ip).is_loopback:
                raise ValueError("Use the Vision Pro's address. No camera session started.")
            if (robot == BENI_HOTSPOT and ipaddress.IPv4Address(source) in HOTSPOT_NETWORK
                    and ipaddress.IPv4Address(ip) not in HOTSPOT_NETWORK):
                raise ValueError("The only route to that address goes through Beni. Join the headset "
                                 "to the same hotspot or connect a second Mac interface to its network.")
        print(f"In BecomeBeni on Vision Pro, enter Mac address {source} alone. "
              "The app adds the port. Choose Connect, then Open FPV view.")
        if robot:
            print("The Mac will wait two minutes for the headset before giving up. "
                  "Ctrl-C stops the session.")
        args += ["--headset-ip", ip]
    else:
        args.append("--check-preview")
    server.main(args)


if __name__ == "__main__":
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print("Preview closed.")
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        raise SystemExit(str(error)) from error
