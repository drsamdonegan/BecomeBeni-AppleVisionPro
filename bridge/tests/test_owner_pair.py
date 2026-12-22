"""Button-confirmed pairing against a simulated Bluetooth peripheral. No radio operations."""
import asyncio
from unittest.mock import AsyncMock, Mock

import pytest


def test_owner_button_only(tmp_path):
    pytest.importorskip("nebi.ble")
    from nebi.sim.ble import MockBlePeripheral
    from benibridge.owner_pair import MdTsIdentityStore, NebiBleClient, authorize, load_pair

    robot = MockBlePeripheral(require_button_auth=True, authorized=False, encrypted_handshake_required=True)
    client = NebiBleClient(mock_peripheral=robot, security_mode="md-ts",
                           identity_store=MdTsIdentityStore(in_memory=True))
    button = Mock(side_effect=robot.press_pairing_button)
    for name in ("sync_country_code", "query_wifi_credentials_once", "bootstrap_wifi_credentials"):
        setattr(client, name, AsyncMock(side_effect=AssertionError("unexpected configuration access")))

    async def exercise():
        await asyncio.wait_for(authorize(client, robot.address, button, tmp_path), 4)
        button.assert_called_once()
        assert not client.is_connected
        path = tmp_path / "pair.json"
        assert path.stat().st_mode & 0o777 == 0o600
        _, pair_id, pub = load_pair(path)
        assert pair_id == client.identity_store.identity.client_id
        assert pub == client.robot_public_key
        with pytest.raises(FileExistsError):
            await authorize(client, robot.address, button, tmp_path)
        button.assert_called_once()

    asyncio.run(exercise())


def test_declined_handshake_does_not_store_pairing(tmp_path):
    pytest.importorskip("nebi.ble")
    from benibridge.owner_pair import authorize
    client = AsyncMock()
    client.perform_md_ts_handshake.return_value = False
    with pytest.raises(RuntimeError, match="confirm"):
        asyncio.run(authorize(client, "simulated", Mock(), tmp_path))
    assert not list(tmp_path.iterdir())
    client.close.assert_awaited_once()


def test_load_pair_refuses_a_file_others_can_read(tmp_path):
    import json
    import os
    from benibridge.pairing import load_pair
    path = tmp_path / "pair.json"
    path.write_text(json.dumps({"identity_priv": "11" * 32, "pair_id": "22" * 16, "device_pub": "33" * 32}))
    os.chmod(path, 0o644)
    with pytest.raises(ValueError):
        load_pair(path)
    os.chmod(path, 0o600)
    assert len(load_pair(path)[1]) == 16
