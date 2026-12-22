"""Give the BecomeBeni app on Vision Pro this Mac's Beni pairing, once:

    python -m benibridge.fpv_install <device id>

Copies only the three values a Beni session needs (from ~/.config/beni-fpv/pair.json) into the
app's own container as Library/beni-owner-v1.json, reads the copy back and compares it. The app
moves it into its Keychain and deletes the file the first time it opens. Nothing else is copied,
and no other app is touched.

Set BECOMEBENI_BUNDLE_ID to the bundle id you built the app with (default com.example.becomebeni).
The headset must be paired with this Mac in Xcode and unlocked; `xcrun devicectl list devices`
shows its id.
"""
from __future__ import annotations

import hmac
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from .pairing import PROFILE

BUNDLE = os.environ.get("BECOMEBENI_BUNDLE_ID", "com.example.becomebeni")  # as built in Xcode
OWNER = "beni-owner-v1.json"
OWNER_KEYS = {"identity_priv": 32, "pair_id": 16, "device_pub": 32}


def devicectl(*args, seconds=15):
    done = subprocess.run(["xcrun", "devicectl", *args], capture_output=True, text=True, timeout=seconds)
    if done.returncode != 0:
        raise RuntimeError(f"devicectl {' '.join(args[:3])} failed: {done.stderr.strip()[-200:]}")
    return done.stdout


def owner_identity(path):
    """Only the three values a Beni session needs, checked, as the JSON the app reads."""
    data = json.loads(Path(path).read_text())
    out = {}
    for key, size in OWNER_KEYS.items():
        value = data.get(key)
        if not isinstance(value, str) or len(bytes.fromhex(value)) != size:
            raise ValueError(f"pair.json has no valid {key}")
        out[key] = value.lower()
    return json.dumps(out, sort_keys=True).encode()


def share_owner(target, device=devicectl, path=None):
    """Leave Beni's owner identity in the app's container and read it back. On this Mac the copy
    lives only inside a private temporary folder, removed at once. False if there is no pairing."""
    path = PROFILE if path is None else Path(path)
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
            raise RuntimeError("Beni pairing copy verification failed")
    return True


def main(argv):
    if len(argv) != 1:
        print(__doc__)
        return 2
    if not share_owner(argv[0]):
        print("No Beni pairing on this Mac yet. Run python -m benibridge.owner_pair first.")
        return 1
    print(f"Verified: {BUNDLE} on {argv[0]} has this Mac's Beni pairing. Open BecomeBeni.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
