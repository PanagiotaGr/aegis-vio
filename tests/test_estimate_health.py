from aegis_vio.navigation.estimate_health import effective_risk, fresh_stamp, imu_gap_valid


def test_stale_estimate_cannot_authorize_motion_with_fresh_imu():
    now = 1_000_000_000
    assert effective_risk(.1, False, now, now-10_000_000, now-500_000_000) == 1
    assert effective_risk(.1, False, now, now-10_000_000, now-150_000_000) == .1


def test_missing_future_failed_or_nonfinite_health_fails_closed():
    for imu, est in ((None, 0), (0, None), (100, 101), (101, 100)):
        assert effective_risk(.1, False, 100, imu, est) == 1
    assert effective_risk(.1, True, 100, 100, 100) == 1
    assert effective_risk(float("nan"), False, 100, 100, 100) == 1
    assert not fresh_stamp(100, 101)


def test_actual_imu_gap_not_masked_by_camera_events():
    assert imu_gap_valid(None, 0)
    assert imu_gap_valid(0, 250_000_000)
    assert not imu_gap_valid(0, 250_000_001)
    assert not imu_gap_valid(10, 9)
    assert not imu_gap_valid(10, 10)
