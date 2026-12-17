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
                          verified=False, healthy=True, correction_stamp=1) is None
    assert policy.release(1, 3, [0., 0., 0.], np.zeros((3, 3)), np.zeros((2, 2)),
                          verified=True, healthy=True, correction_stamp=1) is not None
    assert policy.release(1, 3, [0., 0., 0.], np.zeros((3, 3)), np.zeros((2, 2)),
                          verified=True, healthy=True, correction_stamp=1) is None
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

def test_invalid_scan_and_wrong_historical_stamp():
    policy = Quarantine(0.25)
    assert policy.admit(Scan(1, np.empty((0, 2))), True, 0.1) == "reject"
    assert policy.admit(Scan(2, np.array([[1., 0.]])), False, 0.1) == "quarantine"
    assert policy.release(2, 3, [0., 0., 0.], np.zeros((3, 3)), np.zeros((2, 2)),
                          verified=True, healthy=True, correction_stamp=3) is None
    assert 2 in policy.pending


def test_sequence_balanced_calibration():
    from research.map_integrity.calibration import evaluate_scale, fit_scale

    data = {"long": (np.ones(100), np.ones(100)), "short": ([4.], [1.])}
    scale = fit_scale(data, target=0.75)
    assert scale == 4.0
    report = evaluate_scale(data, {"heldout": ([2., 8.], [1., 1.])}, scale)
    assert report["macro_coverage"] == 0.5
    with pytest.raises(ValueError):
        evaluate_scale(data, data, scale)


def test_ray_map_labels_and_false_free():
    from research.map_integrity.occupancy import Occupancy, compare, ray_cells

    assert list(ray_cells((0, 0), (2, 0))) == [(0, 0), (1, 0), (2, 0)]
    ref, pred = Occupancy(1.), Occupancy(1.)
    ref.update([0.1, 0.1], [[2.1, 0.1]])
    pred.update([0.1, 0.1], [[3.1, 0.1]])
    assert ref.labels() == ({(2, 0)}, {(0, 0), (1, 0)})
    assert compare(pred, ref)["false_free_cells_on_reference_occupied"] == 1
    assert compare(pred, ref)["predicted_cells_outside_reference"] == 1


def test_occupancy_replay():
    from research.map_integrity.occupancy_benchmark import run as run_occupancy

    result = run_occupancy(7)
    assert result == run_occupancy(7)
    assert result["methods"]["always"]["admitted"] == 80
    assert result["methods"]["weighted"]["admitted"] == 80
    assert 0 <= result["methods"]["quarantine"]["completeness"] <= 1
    assert run_occupancy(7, "overconfident")["scenario"] == "overconfident"
