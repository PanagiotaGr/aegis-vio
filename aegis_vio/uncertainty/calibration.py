"""Held-out calibration of scalar estimator-risk scores.

The estimator produces a bounded diagnostic score, not a probability.  This
module maps that score to an empirical probability of a future failure using a
sequence-disjoint calibration split.  It intentionally has no dependency on a
machine-learning library so the navigation core can use it at runtime.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def _validate(scores, labels):
    x = np.asarray(scores, dtype=float).reshape(-1)
    y = np.asarray(labels, dtype=int).reshape(-1)
    if (len(x) == 0 or x.shape != y.shape or not np.isfinite(x).all()
            or np.any((x < 0.0) | (x > 1.0)) or not np.isin(y, [0, 1]).all()
            or len(np.unique(y)) < 2):
        raise ValueError("Calibration requires finite scores in [0, 1] and both labels")
    return x, y


@dataclass(frozen=True)
class RiskCalibration:
    """Monotonic empirical mapping from raw risk to failure probability."""

    score_knots: tuple[float, ...]
    probability_knots: tuple[float, ...]
    sample_count: int
    smoothing: float

    def __post_init__(self) -> None:
        x = np.asarray(self.score_knots, dtype=float)
        p = np.asarray(self.probability_knots, dtype=float)
        if (x.ndim != 1 or p.shape != x.shape or len(x) < 2
                or not np.isfinite(x).all() or not np.isfinite(p).all()
                or np.any(np.diff(x) <= 0) or np.any(np.diff(p) < -1e-12)
                or np.any((x < 0) | (x > 1)) or np.any((p < 0) | (p > 1))
                or self.sample_count < 2 or not np.isfinite(self.smoothing)
                or self.smoothing <= 0):
            raise ValueError("Invalid risk calibration profile")

    @classmethod
    def fit(cls, scores, labels, *, smoothing: float = 0.5) -> RiskCalibration:
        """Fit an isotonic empirical failure-probability mapping.

        ``scores`` and ``labels`` must come from a calibration split that is
        disjoint from the evaluation sequence. Beta smoothing prevents a small
        calibration set from producing exact zero/one probabilities. Pooled
        adjacent violators enforce monotonicity without assuming a logistic
        shape.
        """
        x, y = _validate(scores, labels)
        if not np.isfinite(smoothing) or smoothing <= 0:
            raise ValueError("smoothing must be positive and finite")
        order = np.argsort(x, kind="stable")
        sx, sy = x[order], y[order]
        blocks: list[list[float | int]] = []
        for score, label in zip(sx, sy):
            blocks.append([float(score), int(label), 1, (float(label) + smoothing) / (1 + 2 * smoothing)])
            while len(blocks) >= 2 and blocks[-2][3] > blocks[-1][3]:
                left, right = blocks[-2], blocks[-1]
                count = int(left[2]) + int(right[2])
                positives = int(left[1]) + int(right[1])
                probability = (positives + 2 * smoothing) / (count + 2 * smoothing)
                blocks[-2:] = [[
                    (float(left[0]) * int(left[2]) + float(right[0]) * int(right[2])) / count,
                    positives,
                    count,
                    probability,
                ]]
        knots = np.asarray([float(block[0]) for block in blocks])
        probabilities = np.asarray([float(block[3]) for block in blocks])
        # Duplicate scores can arise when adjacent observations share a score.
        # Keep the last monotonic value at each score for interpolation.
        unique = np.unique(knots)
        probabilities = np.asarray([probabilities[np.flatnonzero(knots == value)[-1]] for value in unique])
        return cls(tuple(unique), tuple(probabilities), len(x), float(smoothing))

    def predict(self, scores) -> np.ndarray:
        """Return calibrated failure probabilities for raw risk scores."""
        x = np.asarray(scores, dtype=float)
        if not np.isfinite(x).all() or np.any((x < 0) | (x > 1)):
            raise ValueError("Scores must be finite and in [0, 1]")
        return np.interp(x, self.score_knots, self.probability_knots,
                         left=self.probability_knots[0], right=self.probability_knots[-1])


def calibration_metrics(scores, labels, probabilities=None, *, bins: int = 10) -> dict:
    """Report Brier score, expected calibration error, and bin diagnostics."""
    x, y = _validate(scores, labels)
    p = x if probabilities is None else np.asarray(probabilities, dtype=float).reshape(-1)
    if p.shape != y.shape or not np.isfinite(p).all() or np.any((p < 0) | (p > 1)):
        raise ValueError("Probabilities must be finite and in [0, 1]")
    if type(bins) is not int or bins < 2:
        raise ValueError("bins must be an integer >= 2")
    edges = np.linspace(0.0, 1.0, bins + 1)
    rows = []
    ece = 0.0
    for i in range(bins):
        mask = (p >= edges[i]) & ((p < edges[i + 1]) if i < bins - 1 else (p <= edges[i + 1]))
        if not np.any(mask):
            continue
        confidence = float(np.mean(p[mask]))
        frequency = float(np.mean(y[mask]))
        weight = float(np.mean(mask))
        ece += weight * abs(confidence - frequency)
        rows.append({"lower": float(edges[i]), "upper": float(edges[i + 1]),
                     "samples": int(np.sum(mask)), "mean_probability": confidence,
                     "empirical_frequency": frequency})
    return {"samples": len(y), "brier": float(np.mean((p - y) ** 2)),
            "ece": float(ece), "empirical_failure_rate": float(np.mean(y)), "bins": rows}
