from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

FIXTURE = Path(__file__).resolve().parents[2] / "fixtures" / "testsrc_640x480_30fps.h265"


@pytest.fixture
def clip() -> Path:
    assert FIXTURE.exists(), "generate the fixture clip first (see README)"
    return FIXTURE


@pytest.fixture(autouse=True)
def calibration_store(tmp_path_factory, monkeypatch):
    """Tests never read or write the owner's lasting calibration store."""
    from benibridge import standing_turn
    store = tmp_path_factory.mktemp("calibration-store")
    monkeypatch.setattr(standing_turn, "CAL_STORE", store)
    return store


@pytest.fixture(autouse=True)
def noise_helper_kept_out(tmp_path_factory, monkeypatch):
    """Tests never build or run the real noise helper unless they ask for it, and never touch the
    owner's remembered Beni noise level."""
    from benibridge import fpv_clean
    monkeypatch.setattr(fpv_clean, "SETTINGS", tmp_path_factory.mktemp("fpv-settings") / "s.json")

    def no_helper():
        raise OSError("no noise helper in tests")
    monkeypatch.setattr(fpv_clean, "spawn_helper", no_helper)


@pytest.fixture(autouse=True)
def posture_bits_never_sent(monkeypatch):
    """Every heartbeat word any test packs has bits 54-55 at zero: nebi 0.2.0 names them a
    posture trigger (HOLD 0, STAND 1, FOLD 2), never sent. The speed gear is bits 56-57."""
    from benibridge import paired_runtime
    if not paired_runtime.ROOT.exists():
        yield
        return
    media = paired_runtime.load()[1]
    pack = media.RcHeartbeat.pack
    seen = []

    def audited(self, *a, **kw):
        word = pack(self, *a, **kw)
        seen.append(word)
        assert (int.from_bytes(word, "little") >> 54) & 3 == 0, "posture trigger bits set"
        return word
    monkeypatch.setattr(media.RcHeartbeat, "pack", audited)
    yield seen
