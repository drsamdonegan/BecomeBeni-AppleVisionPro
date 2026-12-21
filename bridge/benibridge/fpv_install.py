"""BecomeBeni on the headset: give the installed app the Mac's base key (the provisioned key the
code-free pairing signs with). Run by the installer only after a verified install of
the app (BECOMEBENI_BUNDLE_ID, default com.example.becomebeni):

    python -m benibridge.fpv_install <device id>

Copies the Mac key (pan_key.KEY) into BecomeBeni's own
app container (Library/beni-pan-pair-v1.bin), reads it back and compares (pan_key.provision).
It touches no other app.

It also leaves Beni's owner identity (~/.config/beni-fpv/pair.json: the three keys only) as
Library/beni-owner-v1.json, for "Beni direct (no Mac)": the app moves it into its Keychain and
deletes the file the first time it opens. Nothing else is copied.
"""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from . import pan_key

BUNDLE = os.environ.get("BECOMEBENI_BUNDLE_ID", "com.example.becomebeni")  # as built in Xcode


def devicectl(*args, seconds=15):
    done = subprocess.run(["xcrun", "devicectl", *args], capture_output=True, text=True, timeout=seconds)
    if done.returncode != 0:
        raise RuntimeError(f"devicectl {' '.join(args[:3])} failed: {done.stderr.strip()[-200:]}")
    return done.stdout


HOSTS = "beni-mac-hosts.txt"


def mac_hosts(run=subprocess.run):
    """This Mac's .local name and private IPv4 addresses, the ways the headset tries at once."""
    from .fpv_practice import private
    hosts = []
    try:
        name = run(["scutil", "--get", "LocalHostName"], capture_output=True, text=True,
                   timeout=5).stdout.strip()
        if name and all(c.isalnum() or c == "-" for c in name):
            hosts.append(name + ".local")
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        text = run(["ifconfig"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        text = ""
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0] == "inet" and private(parts[1]) and parts[1] not in hosts:
            hosts.append(parts[1])
    return hosts[:8]


def share_hosts(target, device=devicectl, hosts=None):
    """Leave this Mac's addresses in BecomeBeni's container (Library/beni-mac-hosts.txt)."""
    hosts = mac_hosts() if hosts is None else hosts
    if not hosts:
        return []
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / HOSTS
        path.write_text("\n".join(hosts) + "\n")
        device("device", "copy", "to", "--device", target, "--domain-type", "appDataContainer",
               "--domain-identifier", BUNDLE, "--source", str(path),
               "--destination", "Library/" + HOSTS, seconds=15)
    return hosts


def headset(run=subprocess.run):
    """The one paired, reachable Vision Pro's identifier, or None."""
    import json
    with TemporaryDirectory() as tmp:
        out = Path(tmp) / "devices.json"
        try:
            run(["xcrun", "devicectl", "list", "devices", "--json-output", str(out)],
                capture_output=True, text=True, timeout=15)
            found = json.loads(out.read_text())["result"]["devices"]
        except (OSError, subprocess.SubprocessError, ValueError, KeyError):
            return None
    for d in found:
        props = d.get("hardwareProperties", {})
        conn = d.get("connectionProperties", {})
        if props.get("platform") in ("visionOS", "xrOS") and props.get("reality") == "physical" \
                and conn.get("pairingState") == "paired" and conn.get("tunnelState") != "unavailable":
            return props.get("udid") or d.get("identifier")
    return None


def refresh_in_background(log=print):
    """At launch: give the headset this Mac's current addresses, quietly, if it is reachable."""
    import threading

    def work():
        try:
            target = headset()
            if target:
                hosts = share_hosts(target)
                if hosts:
                    log(f"  Told the Vision Pro where this Mac is ({', '.join(hosts)}).")
        except Exception:
            pass
    threading.Thread(target=work, daemon=True).start()


OWNER = "beni-owner-v1.json"
OWNER_KEYS = {"identity_priv": 32, "pair_id": 16, "device_pub": 32}


def owner_identity(path):
    """Only the three values a Beni session needs, checked, as the JSON the app reads."""
    import json
    data = json.loads(Path(path).read_text())
    out = {}
    for key, size in OWNER_KEYS.items():
        value = data.get(key)
        if not isinstance(value, str) or len(bytes.fromhex(value)) != size:
            raise ValueError(f"pair.json has no valid {key}")
        out[key] = value.lower()
    return json.dumps(out, sort_keys=True).encode()


def share_owner(target, device=devicectl, path=None):
    """Leave Beni's owner identity in BecomeBeni's container (Library/beni-owner-v1.json) and read it
    back. The file stays on this Mac only inside a private temporary folder, removed at once."""
    import hmac
    import os
    from . import pilot
    path = pilot.PROFILE if path is None else Path(path)
    if not path.exists():
        return False
    body = owner_identity(path)
    domain = ("--device", target, "--domain-type", "appDataContainer", "--domain-identifier", BUNDLE)
    with TemporaryDirectory() as tmp:
        os.chmod(tmp, 0o700)
        local = Path(tmp) / OWNER
        with open(local, "xb", opener=lambda name, flags: os.open(name, flags, 0o600)) as f:
            f.write(body)
        device("device", "copy", "to", *domain, "--source", str(local), "--destination", "Library/" + OWNER,
               seconds=15)
        check = Path(tmp) / "check.json"
        device("device", "copy", "from", *domain, "--source", "Library/" + OWNER,
               "--destination", str(check), seconds=15)
        if not hmac.compare_digest(check.read_bytes(), body):
            raise RuntimeError("Beni owner copy verification failed")
    return True


def provision(target, device=devicectl, path=pan_key.KEY, owner=None):
    pan_key.provision(device, target, path=path, bundle=BUNDLE)
    try:
        share_hosts(target, device)
    except Exception as exc:
        print(f"Mac addresses not left on the headset ({type(exc).__name__}); Bonjour still finds it.")
    try:
        if share_owner(target, device, owner):
            print("Verified Beni pairing for Beni direct (no Mac).", flush=True)
        else:
            print("No Beni pairing on this Mac yet: Beni direct (no Mac) stays off.")
    except Exception as exc:
        print(f"Beni pairing not copied for Beni direct ({type(exc).__name__}); the Mac path is unaffected.")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    provision(sys.argv[1])
    print("BecomeBeni can now join this Mac with no code.")
