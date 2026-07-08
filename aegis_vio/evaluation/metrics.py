"""Evaluation metrics for VIO accuracy and failure detection.

The functions in this module deliberately avoid claiming benchmark performance.
They provide reproducible metric implementations that experiments can call.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DetectionMetrics:
    """Binary failure-detection metrics."""

    precision: float
    recall: float
    false_alarm_rate: float
    f1: float
    time_to_detection: float | None


def absolute_trajectory_error(estimated_xyz: np.ndarray, reference_xyz: np.ndarray) -> dict[str, float]:
    """Compute translational ATE without alignment."""
    est = np.asarray(estimated_xyz, dtype=float)
    ref = np.asarray(reference_xyz, dtype=float)
    if est.shape != ref.shape or est.ndim != 2 or est.shape[1] != 3:
        raise ValueError("estimated_xyz and reference_xyz must both have shape (N, 3)")
    err = np.linalg.norm(est - ref, axis=1)
    return {
        "ate_rmse": float(np.sqrt(np.mean(err**2))),
        "ate_mean": float(np.mean(err)),
        "ate_median": float(np.median(err)),
        "ate_max": float(np.max(err)),
    }


def relative_pose_error(
    estimated_xyz: np.ndarray, reference_xyz: np.ndarray, delta: int = 1
) -> dict[str, float]:
    """Compute translational relative pose error over a fixed frame interval."""
    if delta <= 0:
        raise ValueError("delta must be positive")
    est = np.asarray(estimated_xyz, dtype=float)
    ref = np.asarray(reference_xyz, dtype=float)
    if est.shape != ref.shape or est.ndim != 2 or est.shape[1] != 3:
        raise ValueError("estimated_xyz and reference_xyz must both have shape (N, 3)")
    if len(est) <= delta:
        raise ValueError("trajectory is too short for the requested delta")
    est_rel = est[delta:] - est[:-delta]
    ref_rel = ref[delta:] - ref[:-delta]
    err = np.linalg.norm(est_rel - ref_rel, axis=1)
    return {
        "rpe_rmse": float(np.sqrt(np.mean(err**2))),
        "rpe_mean": float(np.mean(err)),
        "rpe_median": float(np.median(err)),
        "rpe_max": float(np.max(err)),
    }


def ate_rmse(est_xyz: np.ndarray, gt_xyz: np.ndarray) -> float:
    """Backward-compatible ATE RMSE helper."""
    return absolute_trajectory_error(est_xyz, gt_xyz)["ate_rmse"]


def rpe_rmse(est_xyz: np.ndarray, gt_xyz: np.ndarray, delta: int = 1) -> float:
    """Backward-compatible RPE RMSE helper."""
    return relative_pose_error(est_xyz, gt_xyz, delta=delta)["rpe_rmse"]


def detection_metrics(
    risk_score: np.ndarray,
    failure_label: np.ndarray,
    threshold: float,
    timestamps: np.ndarray | None = None,
) -> DetectionMetrics:
    """Evaluate thresholded risk as a failure detector."""
    scores = np.asarray(risk_score, dtype=float).reshape(-1)
    labels = np.asarray(failure_label, dtype=bool).reshape(-1)
    if scores.shape != labels.shape:
        raise ValueError("risk_score and failure_label must have the same length")
    pred = scores >= threshold
    tp = int(np.sum(pred & labels))
    fp = int(np.sum(pred & ~labels))
    fn = int(np.sum(~pred & labels))
    tn = int(np.sum(~pred & ~labels))
    precision = tp / (tp + fp) if tp + fp else 0.0
    recall = tp / (tp + fn) if tp + fn else 0.0
    far = fp / (fp + tn) if fp + tn else 0.0
    f1 = 2.0 * precision * recall / (precision + recall) if precision + recall else 0.0
    ttd: float | None = None
    if timestamps is not None and np.any(labels):
        t = np.asarray(timestamps, dtype=float).reshape(-1)
        if t.shape != scores.shape:
            raise ValueError("timestamps must have the same length as risk_score")
        first_failure = int(np.argmax(labels))
        later = np.flatnonzero(pred & (np.arange(len(pred)) >= first_failure))
        if later.size:
            ttd = float(t[later[0]] - t[first_failure])
    return DetectionMetrics(float(precision), float(recall), float(far), float(f1), ttd)


def detection_precision_recall(predicted_failure: np.ndarray, true_failure: np.ndarray) -> tuple[float, float]:
    """Backward-compatible precision/recall helper."""
    pred = np.asarray(predicted_failure, dtype=bool)
    truth = np.asarray(true_failure, dtype=bool)
    score = pred.astype(float)
    metrics = detection_metrics(score, truth, threshold=0.5)
    return metrics.precision, metrics.recall
