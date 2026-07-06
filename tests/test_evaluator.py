import numpy as np
import pytest

from src.evaluator import (
    align_trajectory,
    ate_position_rmse,
    normalized_estimation_error_squared,
    position_errors,
    relative_translation_errors,
    rpe_translation_rmse,
    tracking_failure_rate,
    umeyama_alignment,
)


def test_ate_position_rmse_zero_for_identical_trajectories():
    trajectory = np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]])
    assert ate_position_rmse(trajectory, trajectory) == 0.0


def test_position_errors_reject_mismatched_shapes():
    estimated = np.zeros((2, 3))
    ground_truth = np.zeros((3, 3))
    with pytest.raises(ValueError):
        position_errors(estimated, ground_truth)


def test_umeyama_alignment_recovers_translation_and_scale():
    estimated = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    ground_truth = 2.0 * estimated + np.array([3.0, -1.0, 0.5])

    transform = umeyama_alignment(estimated, ground_truth)
    aligned = transform.apply(estimated)

    assert transform.scale == pytest.approx(2.0)
    np.testing.assert_allclose(aligned, ground_truth, atol=1e-9)


def test_aligned_ate_is_invariant_to_global_similarity_transform():
    estimated = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [2.0, 1.0, 0.0],
        ]
    )
    ground_truth = 1.5 * estimated + np.array([10.0, -4.0, 2.0])

    assert ate_position_rmse(estimated, ground_truth, align=True) == pytest.approx(0.0, abs=1e-9)
    np.testing.assert_allclose(align_trajectory(estimated, ground_truth), ground_truth, atol=1e-9)


def test_relative_translation_errors_measure_local_drift():
    estimated = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.2, 0.0, 0.0]])
    ground_truth = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])

    errors = relative_translation_errors(estimated, ground_truth)

    np.testing.assert_allclose(errors, np.array([0.0, 0.2]))
    assert rpe_translation_rmse(estimated, ground_truth) == pytest.approx(np.sqrt((0.0**2 + 0.2**2) / 2.0))


def test_nees_matches_mahalanobis_form():
    errors = np.array([[1.0, 0.0], [0.0, 2.0]])
    covariances = np.array([np.eye(2), 4.0 * np.eye(2)])

    nees = normalized_estimation_error_squared(errors, covariances)

    np.testing.assert_allclose(nees, np.array([1.0, 1.0]), atol=1e-8)


def test_tracking_failure_rate_counts_low_feature_frames():
    counts = np.array([80, 20, 30, 10])

    assert tracking_failure_rate(counts, minimum_features=30) == pytest.approx(0.5)
