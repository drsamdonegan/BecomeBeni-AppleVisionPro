"""The Mac's Beni owner pairing: ~/.config/beni-fpv/pair.json, private to this user."""
from __future__ import annotations

import json
import os
from pathlib import Path
import stat

from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey

HOME = Path.home() / ".config" / "beni-fpv"
PROFILE = HOME / "pair.json"


def load_pair(path: Path):
    """Read and check a private pairing file: the X25519 key, the 16-byte pair id and Beni's
    32-byte public key. Refuses links, other users' files and files readable by others."""
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), "rb") as stream:
        info = os.fstat(stream.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_mode & 0o077 or info.st_size > 32768):
            raise ValueError("Use a private owner pairing file (mode 600)")
        try:
            values = json.load(stream)
            private = X25519PrivateKey.from_private_bytes(bytes.fromhex(values["identity_priv"]))
            pair_id = bytes.fromhex(values["pair_id"])
            public = bytes.fromhex(values["device_pub"])
            if len(pair_id) != 16 or len(public) != 32:
                raise ValueError
        except (KeyError, ValueError, TypeError):
            raise ValueError("Invalid Beni owner pairing") from None
        return private, pair_id, public
