"""The Mac's private 32-byte base key, shared with the BecomeBeni app over the paired developer
connection (never over the network). Create it once with:  python -m benibridge.pan_key --create"""
from __future__ import annotations

import hmac
import os
from pathlib import Path
import secrets
import stat
from tempfile import TemporaryDirectory

_LEGACY = Path.home() / "Library/Application Support/Beni Pan/Pair/beni-pan-pair-v1.bin"
_HOME = Path.home() / "Library/Application Support/BecomeBeni/beni-pan-pair-v1.bin"
KEY = _LEGACY if _LEGACY.exists() and not _HOME.exists() else _HOME
BUNDLE = os.environ.get("BECOMEBENI_BUNDLE_ID", "com.example.becomebeni")  # as built in Xcode


def load_key(path=KEY):
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), "rb") as file:
        info = os.fstat(file.fileno())
        data = file.read(33) if stat.S_ISREG(info.st_mode) else b""
        if len(data) != 32 or info.st_uid != os.geteuid() or info.st_mode & 0o077:
            raise ValueError("Check the private BecomeBeni key (python -m benibridge.pan_key --create)")
        return data


def short_key(pair, digits):
    if len(pair) != 32 or len(digits) != 6 or not digits.isascii() or not digits.isdigit():
        raise ValueError("Invalid Beni Pan pairing or code")
    return hmac.digest(pair, b"BeniPan-short-v1/" + digits.encode("ascii"), "sha256")


def provision(device, target, path=KEY, bundle=BUNDLE):
    """Called by the local installer only after a verified BecomeBeni install."""
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if not path.exists():
        with open(path, "xb", opener=lambda name, flags: os.open(name, flags, 0o600)) as f:
            f.write(secrets.token_bytes(32))
    original = load_key(path)
    domain = ("--device", target, "--domain-type", "appDataContainer",
              "--domain-identifier", bundle)
    remote = "Library/" + KEY.name
    device("device", "copy", "to", *domain, "--source", str(path), "--destination", remote,
           seconds=15)
    # Read back only our file in this app, compare in memory, then remove the temporary copy.
    with TemporaryDirectory(dir=path.parent) as tmp:
        check = Path(tmp) / "pair.bin"
        device("device", "copy", "from", *domain, "--source", remote,
               "--destination", str(check), seconds=15)
        if not hmac.compare_digest(check.read_bytes(), original):
            raise RuntimeError("BecomeBeni key verification failed")
    print("Verified pairing for BecomeBeni.", flush=True)


def create(path=_HOME):
    """Write a new random key, readable only by this user. Never replaces an existing key."""
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as file:
        file.write(secrets.token_bytes(32))
    return path


if __name__ == "__main__":
    import sys
    if sys.argv[1:] != ["--create"]:
        raise SystemExit("usage: python -m benibridge.pan_key --create")
    if KEY.exists():
        raise SystemExit(f"A key already exists at {KEY}; leaving it unchanged.")
    print("Created", create())
