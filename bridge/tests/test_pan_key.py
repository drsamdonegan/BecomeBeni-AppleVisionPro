"""Exercise the private Beni Pan pairing path using fresh temporary files."""
import shutil

import pytest

from benibridge.pan_key import BUNDLE, load_key, provision, short_key


def test_short_key_matches_cryptokit_vector():
    pair = bytes(range(32))
    a = short_key(pair, "019705")
    assert a.hex() == "de6aa09aba58e7f012d9ed1a53c6defeb5be44f57a7e7076c064e4a6dc1af1f1"
    assert a != short_key(pair, "019704")
    assert a != short_key(pair, "020705")
    assert a != short_key(bytes(32), "019705")


@pytest.mark.parametrize("digits", ("01970", "0197050", "01970X", "01970９", " 19705"))
def test_reject_bad_digits(digits):
    with pytest.raises(ValueError):
        short_key(bytes(32), digits)


def test_pair_file_is_private_and_isolated(tmp_path):
    path = tmp_path/"mac"/"test.bin"
    stash = tmp_path/"test-device"
    def fake(*args, seconds):
        assert args[:2] == ("device", "copy")
        assert args[3:9] == ("--device", "headset", "--domain-type", "appDataContainer",
                              "--domain-identifier", BUNDLE)
        src, dest = args[10], args[12]
        if args[2] == "to":
            assert dest == "Library/beni-pan-pair-v1.bin"
            shutil.copyfile(src, stash)
        else:
            assert args[2] == "from" and src == "Library/beni-pan-pair-v1.bin"
            shutil.copyfile(stash, dest)

    provision(fake, "headset", path)
    first = load_key(path)
    provision(fake, "headset", path)
    assert stash.read_bytes() == load_key(path) == first and len(first) == 32
    assert list(path.parent.iterdir()) == [path]
    path.chmod(0o644)
    with pytest.raises(ValueError):
        load_key(path)
    path.chmod(0o600)
    path.write_bytes(bytes(33))
    with pytest.raises(ValueError):
        load_key(path)
    link = tmp_path/"link"
    link.symlink_to(path)
    with pytest.raises(OSError):
        load_key(link)


def test_provision_can_target_beni_nod(tmp_path):
    path = tmp_path/"mac"/"test.bin"
    seen = []
    stash = tmp_path/"nod-device"
    def fake(*args, seconds):
        seen.append(args[8])
        if args[2] == "to":
            shutil.copyfile(args[10], stash)
        else:
            shutil.copyfile(stash, args[12])

    provision(fake, "headset", path, bundle="com.example.becomebeni")
    assert seen == ["com.example.becomebeni"]*2
    assert stash.read_bytes() == load_key(path)


def test_create_writes_private_key_once(tmp_path):
    from benibridge.pan_key import create
    path = create(tmp_path / "k" / "key.bin")
    assert len(load_key(path)) == 32
    with pytest.raises(FileExistsError):
        create(path)
