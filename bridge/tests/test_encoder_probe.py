import pytest
pytest.importorskip('nebi')
from benibridge.encoder_probe import EncoderProbe
from benibridge.check_sdk_encoder import inspect_output, observe


def sample(i, mask=127, n=2, bad=False):
    obj = EncoderProbe().envelope()
    obj.data.version = 1
    obj.data.batch_seq = (2**32 - 10 + i) % 2**32
    for j in range(n):
        joint = obj.data.joints.add()
        joint.sample_ts_ns = (2*i+j+1)*20_000_000
        joint.online_mask = mask
        joint.position.extend([0.]*6+[float("nan") if bad and j else .1])
        joint.velocity.extend([0.]*7)
    return obj.SerializeToString()


@pytest.mark.parametrize("mask,n,expected", [(127,2,True),(64,2,True),(63,2,False),(127,1,False),(127,0,False)])
def test_encoder(mask,n,expected):
    rows = [f"batch {i*40000} {sample(i,mask,n).hex()}\n" for i in range(250)]
    report = inspect_output(("".join(rows)+"end 10000000 100").encode())
    e = report["encoder"]
    assert (e["result"] == "50 Hz observed") == expected
    assert e["samples_with_both_wheels"] == (250*n if mask == 127 else 0)
    assert not report["motion_authorized"] and not report["camera_requested"]
    if expected:
        assert e["device_sample_hz"] == 50 and e["received_batches_hz"] == 25


def test_invalid_second_discards_entire_pair_and_duplicates():
    e = EncoderProbe()
    e.observe(sample(1, bad=True), 0.)
    assert not e.samples
    e.observe(sample(2), .04)
    e.observe(sample(2), .05)
    e.observe(sample(4), .12)
    assert e.samples == 4 and e.missing == 1
    assert e.rejected == {"joint_vector":1,"order":1}


def test_stale():
    e = EncoderProbe()
    for i in range(150):
        e.observe(sample(i), i*.04)
    assert e.report(6.2)["result"] == "irregular or stale"


def test_refuse_incomplete_or_non_sdk(tmp_path):
    with pytest.raises(ValueError):
        inspect_output(b"")
    path = tmp_path/"file"
    path.write_text('{"owner":true}')
    for mode in (0o644,0o600):
        path.chmod(mode)
        with pytest.raises(ValueError):
            observe(path, helper="must-not-run")
