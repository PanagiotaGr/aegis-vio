import numpy as np
import pytest

from aegis_vio.evaluation.odometry_comparison import compare_odometry


def test_paired_comparison_removes_only_initial_translation():
    gt = [(0, 0, 0, .15), (100, 1, 0, .15), (200, 2, 0, .15)]
    est = [(50, .5, 0, .15), (150, 1.5, 0, .15)]
    wheel = [(0, 10, 0, 0), (100, 11, 0, 0), (200, 12, 0, 0)]
    report = compare_odometry(gt, est, wheel, 100)
    assert report["paired_associations"] == 2
    assert report["estimator_absolute"]["rmse_m"] < 1e-12
    assert report["paired_displacement"]["wheel_odometry"]["rmse_m"] < 1e-12
    assert np.isclose(report["paired_displacement"]["stationary"]["rmse_m"], np.sqrt(.5))


def test_exact_integer_timestamps_and_no_extrapolation():
    base = 1_403_715_000_000_000_000
    gt = [(base, 0, 0, 0), (base+4, 4, 0, 0)]
    est = [(base-1, 0, 0, 0), (base+1, 1, 0, 0), (base+4, 4, 0, 0)]
    result = compare_odometry(gt, est, gt, 4)
    assert result["absolute_associations"] == result["paired_associations"] == 2
    assert result["estimator_absolute"]["rmse_m"] == 0
    assert compare_odometry(gt, est, [], 2)["absolute_associations"] == 1
    assert compare_odometry(gt, est, [], 2)["paired_displacement"] is None


def test_reject_invalid_positions():
    with pytest.raises(ValueError):
        compare_odometry([(0, np.nan, 0, 0)], [], [])
    with pytest.raises(ValueError, match="max_gap_ns"):
        compare_odometry([], [], [], 0)
