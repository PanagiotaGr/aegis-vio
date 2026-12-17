"""Regression tests for isolated map integrity prototype."""
import numpy as np
import pytest

from research.map_integrity.benchmark import run
from research.map_integrity.integrity import Quarantine, Scan, spatial_score, transform


def test_spatial_score_translation_and_yaw():
    p = np.array([[0., 0.], [4., 0.]])
    pose = [0., 0., 0.]
    cov = np.diag([0.01, 0.01, 0.04])
    assert spatial_score(p[:1], pose, cov, np.zeros((2, 2))) == pytest.approx(0.1)
    assert spatial_score(p, pose, cov, np.zeros((2, 2))) == pytest.approx(np.sqrt(0.65))
    assert np.allclose(transform([[1., 0.]], [2., 3., np.pi / 2]), [[2., 4.]])


def test_invalid_covariance():
    with pytest.raises(ValueError):
        spatial_score([[1., 0.]], [0., 0., 0.], -np.eye(3), np.eye(2))


def test_quarantine_verification_and_expiry():
    policy = Quarantine(0.25, capacity=2, max_age=5)
    scan = Scan(1, np.array([[1., 0.]]))
    assert policy.admit(scan, False, 0.1) == "quarantine"
    assert policy.admit(scan, True, 0.1) == "reject"
    assert policy.release(1, 2, [0., 0., 0.], np.zeros((3, 3)), np.zeros((2, 2)),
                          verified=False, healthy=True) is None
    assert policy.release(1, 3, [0., 0., 0.], np.zeros((3, 3)), np.zeros((2, 2)),
                          verified=True, healthy=True) is not None
    assert policy.release(1, 3, [0., 0., 0.], np.zeros((3, 3)), np.zeros((2, 2)),
                          verified=True, healthy=True) is None
    policy.admit(Scan(4, scan.points), False, 0.1)
    policy.advance(9)
    assert not policy.pending and policy.expired == 1 and policy.released == 1


def test_capacity_and_nonfinite_risk():
    policy = Quarantine(0.25, capacity=1, max_age=10)
    p = np.array([[1., 0.]])
    assert policy.admit(Scan(1, p), True, float("nan")) == "quarantine"
    policy.admit(Scan(2, p), False, 0.1)
    assert list(policy.pending) == [2] and policy.evicted == 1


def test_benchmark_reproducibility_and_accounting():
    report = run(7)
    assert report == run(7)
    assert report["methods"]["always"]["admitted"] == 80
    assert report["methods"]["quarantine"]["admitted"] <= 80
    for result in report["methods"].values():
        assert 0 <= result["iou"] <= 1
        assert 0 <= result["completeness"] <= 1
