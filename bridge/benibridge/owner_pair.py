"""Explicit, owner-confirmed Bluetooth pairing only. Never runs as part of viewing."""
from __future__ import annotations

import asyncio
import contextlib
import json
import os
from pathlib import Path
import stat

from bleak import BleakScanner
from nebi.ble import (MdTsIdentityStore, NebiBleClient, NEBI_BLE_ALT_SERVICE_UUID,
                      NEBI_BLE_COMPANY_ID, NEBI_BLE_SERVICE_UUID)

from .paired import load_pair

HOME = Path.home() / ".config" / "beni-fpv"


async def select_beni():
    adverts = await BleakScanner.discover(timeout=5, return_adv=True,
                                          service_uuids=[NEBI_BLE_SERVICE_UUID, NEBI_BLE_ALT_SERVICE_UUID])
    matches = [dev.address for dev, adv in adverts.values()
               if (adv.local_name or dev.name or "").lower().startswith("beni-")
               and NEBI_BLE_COMPANY_ID in adv.manufacturer_data]
    if len(matches) != 1:
        raise RuntimeError(f"Expected one advertising Beni, found {len(matches)}. Close Pilot and check Bluetooth.")
    return matches[0]


async def authorize(client, address, prompt, folder: Path):
    pair = folder / "pair.json"
    if pair.exists() or pair.is_symlink():
        raise FileExistsError("Existing pairing preserved. No new connection attempted.")
    try:
        await client.connect(address=address, timeout=12)
        ok = await client.perform_md_ts_handshake(wait_for_button_sec=60, on_awaiting_button=prompt,
                                                 initial_probe_timeout=3)
        if not ok or not client.md_ts_active:
            raise RuntimeError("Beni did not confirm a secure owner session")
        owner = client.identity_store.identity
        record = dict(identity_priv=owner.private_key_bytes.hex(), pair_id=owner.client_id.hex(),
                      device_pub=client.robot_public_key.hex())
        # Keep retry identity until a complete viewer profile is safely in place.
        tmp = folder / "pair.tmp"
        with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
            json.dump(record, f)
            f.flush()
            os.fsync(f.fileno())
        try:
            load_pair(tmp)
            os.link(tmp, pair)
        finally:
            tmp.unlink()
    finally:
        await client.close()


async def main():
    HOME.mkdir(exist_ok=True, mode=0o700, parents=True)
    meta = HOME.lstat()
    if not stat.S_ISDIR(meta.st_mode) or meta.st_uid != os.geteuid() or meta.st_mode & 0o077:
        raise RuntimeError("A private, owner-only profile directory is required")
    if (HOME / "pair.json").exists():
        raise RuntimeError("Existing pairing preserved. No new connection attempted.")
    retry = HOME / "pending.json"
    if retry.is_symlink():
        raise RuntimeError("Unexpected pairing profile link")
    client = NebiBleClient(identity_store=MdTsIdentityStore(path=retry), security_mode="md-ts")
    address = await select_beni()
    print("One Beni found. Requesting secure Bluetooth pairing.", flush=True)

    def prompt():
        print("Awaiting physical confirmation on Beni. Release the button at the pairing cue.", flush=True)

    await authorize(client, address, prompt, HOME)
    with contextlib.suppress(FileNotFoundError):
        retry.unlink()
    print("Secure owner pairing confirmed and saved locally. Bluetooth closed.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        raise SystemExit("Pairing cancelled.")
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from None
    except Exception as exc:
        raise SystemExit("Pairing stopped: " + str(getattr(exc, "code", type(exc).__name__))) from None
