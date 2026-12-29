import numpy as np
import pytest

from src.evaluator import (
    align_trajectory,
    ate_position_rmse,
    normalized_estimation_error_squared,
    normalized_innovation_squared,
    position_errors,
    relative_translation_errors,
    rmse,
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


def test_evaluator_rejects_empty_and_malformed_inputs():
    with pytest.raises(ValueError, match="shape"):
        position_errors(np.zeros((2, 2)), np.zeros((2, 2)))
    with pytest.raises(ValueError, match="at least one"):
        position_errors(np.empty((0, 3)), np.empty((0, 3)))
    with pytest.raises(ValueError, match="at least one"):
        rmse([])
    with pytest.raises(ValueError, match="delta must"):
        relative_translation_errors(np.zeros((2, 3)), np.zeros((2, 3)), delta=0)
    with pytest.raises(ValueError, match="more poses"):
        relative_translation_errors(np.zeros((1, 3)), np.zeros((1, 3)), delta=1)
    with pytest.raises(ValueError, match="must not be empty"):
        tracking_failure_rate([])


def test_umeyama_supports_se3_and_rejects_degenerate_scale():
    estimated = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    ground_truth = estimated + np.array([3., -1., .5])
    transform = umeyama_alignment(estimated, ground_truth, with_scale=False)
    assert transform.scale == 1.0
    np.testing.assert_allclose(transform.apply(estimated), ground_truth, atol=1e-9)

    with pytest.raises(ValueError, match="degenerate trajectory"):
        umeyama_alignment(np.zeros((3, 3)), np.ones((3, 3)))


def test_umeyama_handles_reflection_with_proper_rotation():
    estimated = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    reflected = estimated @ np.diag([-1., 1., 1.])
    transform = umeyama_alignment(estimated, reflected)
    assert np.linalg.det(transform.rotation) > 0.0


def test_consistency_metrics_validate_shapes_and_compute_nis():
    with pytest.raises(ValueError, match="errors must"):
        normalized_estimation_error_squared(np.zeros(2), np.eye(2)[None, ...])
    with pytest.raises(ValueError, match="covariances must"):
        normalized_estimation_error_squared(np.zeros((2, 2)), np.zeros((2, 3, 3)))

    innovations = np.array([[1., 0.], [0., 2.]])
    covariances = np.array([np.eye(2), 4. * np.eye(2)])
    np.testing.assert_allclose(
        normalized_innovation_squared(innovations, covariances), [1., 1.]
    )
