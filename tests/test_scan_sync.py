import pytest

from aegis_vio.navigation.scan_sync import ScanSync


def test_invalid_buffer_limits_are_rejected():
    with pytest.raises(ValueError, match="Invalid buffer limits"):
        ScanSync(capacity=0)


def test_wait_for_transform_and_preserve_stamp_and_payload():
    q=ScanSync()
    obj=object()
    q.append(100_000_000,obj)
    assert q.release(90_000_000,200_000_000)==[]
    assert q.release(100_000_000,200_000_000)==[(100_000_000,obj)]
    assert q.forwarded==1
    assert q.release(200_000_000,200_000_000)==[]


def test_no_stale_scan_even_without_new_odom():
    q=ScanSync()
    q.append(100_000_000,"old")
    q.append(600_000_000,"fresh")
    assert q.release(90_000_000,600_000_000)==[]
    assert q.dropped==1
    assert q.release(600_000_000,600_000_000)==[(600_000_000,"fresh")]


def test_bounded_and_duplicate_scan_rejection():
    q=ScanSync(capacity=2,max_span_ns=100,max_age_ns=500)
    for t in (10,20,20,15,30,200):
        q.append(t,t)
    assert len(q.pending)==1
    assert q.dropped==5
    assert q.release(200,200)==[(200,200)]


def test_future_scan_waits_for_clock():
    q=ScanSync()
    q.append(200,"future")
    assert q.release(200,199)==[]
    assert q.release(200,200)==[(200,"future")]
