"""Install only the pinned Beni is Alive transport and media modules, with their MIT license."""
from __future__ import annotations

import hashlib
import importlib
from pathlib import Path
import sys
import tempfile
from urllib.request import urlopen

REVISION = "a1f89a0be9f550e06a8e6c1c556638da9b80e599"
SOURCE = f"https://raw.githubusercontent.com/JameZUK/Beni-is-Alive/{REVISION}"
ROOT = Path(__file__).resolve().parents[1] / ".build" / ("beni-" + REVISION)
DIGESTS = {
    "LICENSE": "9ff0a1ec1f93e14e815272d122f5094c79dca2cbf211f19bad76f20f743bc8f0",
    "beni/__init__.py": "4f949dbc92546e39dfc8d1cfc65591acac631bec620099b20e873fba176be2ef",
    "beni/media.py": "b38020d7561159bdb1e8ae982f8e36b5be021982cc58b42d678838d6ac81934e",
    "beni/secure_session.py": "faf158ea2c08332b46321f2602b40f192ac98bf3d59a8aba93b8cd55308e1a2b",
    "beni/transport/__init__.py": "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
    "beni/transport/core.py": "9962535c4902c0a77f0fff1d8474287d096fbd78541c4e79bd684e2168cd5bb6",
}


def verify(folder: Path) -> None:
    for name, digest in DIGESTS.items():
        file = folder / name
        if not file.is_file() or hashlib.sha256(file.read_bytes()).hexdigest() != digest:
            raise RuntimeError("Paired viewer missing or modified. Check python -m benibridge.paired_runtime")


def install() -> None:
    if ROOT.exists():
        verify(ROOT)
        return
    ROOT.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT.parent) as tmp:
        target = Path(tmp) / "runtime"
        for name in DIGESTS:
            remote = name if name == "LICENSE" else "app/gateway/" + name
            path = target / name
            path.parent.mkdir(parents=True, exist_ok=True)
            with urlopen(f"{SOURCE}/{remote}", timeout=20) as response:
                path.write_bytes(response.read(1_000_000))
        verify(target)
        target.rename(ROOT)


def load():
    verify(ROOT)
    sys.path.insert(0, str(ROOT))
    try:
        core = importlib.import_module("beni.transport.core")
        media = importlib.import_module("beni.media")
        for name in DIGESTS:
            if name.endswith(".py"):
                module = name.removesuffix(".py").removesuffix("/__init__").replace("/", ".")
                if Path(sys.modules[module].__file__).resolve() != (ROOT / name).resolve():
                    raise RuntimeError("Conflicting Beni library. Use the dedicated bridge environment.")
        return core, media
    finally:
        sys.path.pop(0)


if __name__ == "__main__":
    install()
    load()
    print("Verified pinned transport and video reader. No device connection.")
