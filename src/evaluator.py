"""Evaluation metrics for AegisVIO.

The metrics in this module are intentionally dependency-light so they can be
used both in unit tests and in batch experiments.  They follow common VIO/SLAM
reporting practice: align trajectories before absolute-error reporting, report
local relative motion error, and evaluate uncertainty consistency when
covariances are available.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SimilarityTransform:
    """Sim(3) transform used to align an estimated trajectory to ground truth."""

    scale: float
    rotation: np.ndarray
    translation: np.ndarray

    def apply(self, points_xyz: np.ndarray) -> np.ndarray:
        points = _as_xyz(points_xyz)
        return self.scale * (points @ self.rotation.T) + self.translation


def _as_xyz(points_xyz: np.ndarray) -> np.ndarray:
    points = np.asarray(points_xyz, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("trajectory must have shape (N, 3)")
    if len(points) == 0:
        raise ValueError("trajectory must contain at least one pose")
    return points


def _check_same_shape(estimated_xyz: np.ndarray, ground_truth_xyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    estimated = _as_xyz(estimated_xyz)
    ground_truth = _as_xyz(ground_truth_xyz)
    if estimated.shape != ground_truth.shape:
        raise ValueError("estimated and ground-truth trajectories must have the same shape")
    return estimated, ground_truth


def rmse(values: np.ndarray) -> float:
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        raise ValueError("rmse requires at least one value")
    return float(np.sqrt(np.mean(values**2)))


def umeyama_alignment(
    estimated_xyz: np.ndarray,
    ground_truth_xyz: np.ndarray,
    *,
    with_scale: bool = True,
) -> SimilarityTransform:
    """Return the least-squares Sim(3)/SE(3) alignment from estimate to truth.

    This is the standard Umeyama alignment used before reporting absolute
    trajectory error when monocular scale or global frame offset is ambiguous.
    """

    estimated, ground_truth = _check_same_shape(estimated_xyz, ground_truth_xyz)
    n = estimated.shape[0]

    mu_est = estimated.mean(axis=0)
    mu_gt = ground_truth.mean(axis=0)
    est_centered = estimated - mu_est
    gt_centered = ground_truth - mu_gt

    covariance = (gt_centered.T @ est_centered) / n
    u, singular_values, vt = np.linalg.svd(covariance)

    correction = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0.0:
        correction[-1, -1] = -1.0

    rotation = u @ correction @ vt
    if with_scale:
        variance = float(np.mean(np.sum(est_centered**2, axis=1)))
        if variance <= 0.0:
            raise ValueError("cannot estimate scale from a degenerate trajectory")
        scale = float(np.sum(singular_values * np.diag(correction)) / variance)
    else:
        scale = 1.0

    translation = mu_gt - scale * (rotation @ mu_est)
    return SimilarityTransform(scale=scale, rotation=rotation, translation=translation)


def align_trajectory(
    estimated_xyz: np.ndarray,
    ground_truth_xyz: np.ndarray,
    *,
    with_scale: bool = True,
) -> np.ndarray:
    """Align an estimated trajectory to ground truth and return aligned points."""

    transform = umeyama_alignment(estimated_xyz, ground_truth_xyz, with_scale=with_scale)
    return transform.apply(estimated_xyz)


def position_errors(estimated_xyz: np.ndarray, ground_truth_xyz: np.ndarray) -> np.ndarray:
    estimated, ground_truth = _check_same_shape(estimated_xyz, ground_truth_xyz)
    return np.linalg.norm(estimated - ground_truth, axis=1)


def ate_position_rmse(
    estimated_xyz: np.ndarray,
    ground_truth_xyz: np.ndarray,
    *,
    align: bool = False,
    with_scale: bool = True,
) -> float:
    """Absolute Trajectory Error RMSE in metres.

    Set ``align=True`` for the common benchmark protocol where the estimated
    trajectory is first aligned to ground truth with Umeyama Sim(3)/SE(3).
    """

    estimated, ground_truth = _check_same_shape(estimated_xyz, ground_truth_xyz)
    if align:
        estimated = align_trajectory(estimated, ground_truth, with_scale=with_scale)
    return rmse(position_errors(estimated, ground_truth))


def relative_translation_errors(
    estimated_xyz: np.ndarray,
    ground_truth_xyz: np.ndarray,
    *,
    delta: int = 1,
) -> np.ndarray:
    """Relative Pose Error translational component for a fixed frame interval."""

    if delta < 1:
        raise ValueError("delta must be >= 1")
    estimated, ground_truth = _check_same_shape(estimated_xyz, ground_truth_xyz)
    if len(estimated) <= delta:
        raise ValueError("trajectory must contain more poses than delta")

    estimated_motion = estimated[delta:] - estimated[:-delta]
    ground_truth_motion = ground_truth[delta:] - ground_truth[:-delta]
    return np.linalg.norm(estimated_motion - ground_truth_motion, axis=1)


def rpe_translation_rmse(
    estimated_xyz: np.ndarray,
    ground_truth_xyz: np.ndarray,
    *,
    delta: int = 1,
) -> float:
    """Relative Pose Error translation RMSE for local drift reporting."""

    return rmse(relative_translation_errors(estimated_xyz, ground_truth_xyz, delta=delta))


def normalized_estimation_error_squared(errors: np.ndarray, covariances: np.ndarray) -> np.ndarray:
    """Compute NEES values eᵀP⁻¹e for state consistency evaluation."""

    errors = np.asarray(errors, dtype=float)
    covariances = np.asarray(covariances, dtype=float)
    if errors.ndim != 2:
        raise ValueError("errors must have shape (N, D)")
    if covariances.shape != (errors.shape[0], errors.shape[1], errors.shape[1]):
        raise ValueError("covariances must have shape (N, D, D)")

    values = []
    for error, covariance in zip(errors, covariances, strict=True):
        stable = covariance + 1e-9 * np.eye(covariance.shape[0])
        values.append(float(error.T @ np.linalg.solve(stable, error)))
    return np.asarray(values)


def normalized_innovation_squared(innovations: np.ndarray, innovation_covariances: np.ndarray) -> np.ndarray:
    """Compute NIS values vᵀS⁻¹v for measurement consistency evaluation."""

    return normalized_estimation_error_squared(innovations, innovation_covariances)


def tracking_failure_rate(num_tracked_features: np.ndarray, *, minimum_features: int = 30) -> float:
    """Fraction of frames where the visual front-end has too few tracked features."""

    counts = np.asarray(num_tracked_features, dtype=float)
    if counts.size == 0:
        raise ValueError("feature count sequence must not be empty")
    return float(np.mean(counts < minimum_features))
