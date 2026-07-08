"""Evaluation metrics for VIO trajectories and failure detection."""
from __future__ import annotations

import numpy as np


def ate_rmse(est_xyz: np.ndarray, gt_xyz: np.ndarray) -> float:
    est = np.asarray(est_xyz, dtype=float)
    gt = np.asarray(gt_xyz, dtype=float)
    if est.shape != gt.shape or est.ndim != 2 or est.shape[1] != 3:
        raise ValueError("Expected matching Nx3 trajectories")
    return float(np.sqrt(np.mean(np.sum((est - gt) ** 2, axis=1))))


def rpe_rmse(est_xyz: np.ndarray, gt_xyz: np.ndarray, delta: int = 1) -> float:
    est = np.asarray(est_xyz, dtype=float)
    gt = np.asarray(gt_xyz, dtype=float)
    if delta <= 0 or delta >= len(est):
        raise ValueError("delta must be in [1, len(traj)-1]")
    est_rel = est[delta:] - est[:-delta]
    gt_rel = gt[delta:] - gt[:-delta]
    return float(np.sqrt(np.mean(np.sum((est_rel - gt_rel) ** 2, axis=1))))


def detection_precision_recall(predicted_failure: np.ndarray, true_failure: np.ndarray) -> tuple[float, float]:
    pred = np.asarray(predicted_failure, dtype=bool)
    truth = np.asarray(true_failure, dtype=bool)
    tp = float(np.sum(pred & truth))
    fp = float(np.sum(pred & ~truth))
    fn = float(np.sum(~pred & truth))
    precision = tp / max(tp + fp, 1.0)
    recall = tp / max(tp + fn, 1.0)
    return precision, recall
