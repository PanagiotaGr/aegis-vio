"""Timestamp-associated simulator trajectory metrics, independent of ROS."""
from __future__ import annotations

import numpy as np


def _stream(rows):
    unique = {}
    for t, x, y, z in rows:
        t = int(t)
        point = np.array([x, y, z], dtype=float)
        if not np.isfinite(point).all():
            raise ValueError("Nonfinite odometry position")
        unique[t] = point
    times = np.array(sorted(unique), dtype=np.int64)
    points = np.array([unique[t] for t in times], dtype=float).reshape(-1, 3)
    return times, points


def _at(t, times, points, max_gap_ns):
    i = int(np.searchsorted(times, t))
    if i < len(times) and times[i] == t:
        return points[i].copy()
    if i == 0 or i == len(times):
        return None
    gap = int(times[i]) - int(times[i-1])
    if gap > max_gap_ns:
        return None
    fraction = (int(t)-int(times[i-1])) / gap
    return (1-fraction)*points[i-1] + fraction*points[i]


def _error_metrics(estimate, truth):
    errors = np.linalg.norm(estimate-truth, axis=1)
    return {"rmse_m": float(np.sqrt(np.mean(errors**2))),
            "median_m": float(np.median(errors)),
            "max_m": float(errors.max()), "final_m": float(errors[-1])}


def compare_odometry(ground_truth, estimator, wheel, max_gap_ns=100_000_000):
    """Use identical matched timestamps for displacement-only comparisons.

    Simulator truth and VIO are also compared in their declared absolute
    world frame. Wheel odometry may start at zero, so subtract the first
    common position of each stream for the paired displacement metrics.
    No rotation, scale, or fitted alignment is applied. The comparison
    assumes coincident initial axes and never enters the estimator.
    """
    if max_gap_ns <= 0:
        raise ValueError("max_gap_ns must be positive")
    gt_t, gt_p = _stream(ground_truth)
    est_t, est_p = _stream(estimator)
    wheel_t, wheel_p = _stream(wheel)
    absolute, paired = [], []
    for t, p in zip(est_t, est_p):
        truth = _at(t, gt_t, gt_p, max_gap_ns)
        if truth is None:
            continue
        absolute.append((p, truth))
        w = _at(t, wheel_t, wheel_p, max_gap_ns)
        if w is not None:
            paired.append((p, truth, w))
    result = {"unique_estimator_samples": len(est_t),
              "absolute_associations": len(absolute),
              "paired_associations": len(paired), "max_gap_ns": max_gap_ns,
              "estimator_absolute": None, "paired_displacement": None}
    if absolute:
        e, g = np.asarray(absolute).transpose(1, 0, 2)
        result["estimator_absolute"] = _error_metrics(e, g)
    if len(paired) >= 2:
        e, g, w = np.asarray(paired).transpose(1, 0, 2)
        e, g, w = e-e[0], g-g[0], w-w[0]
        result["paired_displacement"] = {
            "estimator": _error_metrics(e, g),
            "wheel_odometry": _error_metrics(w, g),
            "stationary": _error_metrics(np.zeros_like(g), g),
            "ground_truth_path_m": float(np.linalg.norm(np.diff(g, axis=0), axis=1).sum()),
        }
    return result
