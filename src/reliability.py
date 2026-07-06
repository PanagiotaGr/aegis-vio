"""Reliability model for adaptive visual measurement noise.

The module maps frame-level visual quality cues to a reliability value in
``[0, 1]``.  The reliability then inflates the visual measurement covariance:

    R_k = R_0 * (1 + alpha * (1 - rho_k))

where ``rho_k`` is reliability.  This keeps the first research contribution
simple, analyzable, and easy to ablate before replacing the hand-crafted model
with a learned model.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class VisualQuality:
    """Frame-level visual quality cues used by the reliability model.

    Values are deliberately high-level so they can be computed by different
    front-ends.  The defaults represent a neutral, moderately reliable frame.
    """

    feature_count: float
    mean_track_age: float = 1.0
    spatial_spread: float = 0.5
    blur_score: float = 0.0
    brightness: float = 0.5
    flow_residual: float = 0.0
    innovation_norm: float = 0.0


@dataclass(frozen=True)
class ReliabilityWeights:
    """Weights for the logistic reliability model.

    Positive weights increase reliability; negative weights decrease it.
    Inputs are normalized before the dot product so the weights stay
    interpretable across datasets.
    """

    bias: float = -0.2
    feature_count: float = 1.4
    mean_track_age: float = 0.5
    spatial_spread: float = 0.8
    blur_score: float = -1.2
    brightness_balance: float = 0.5
    flow_residual: float = -0.9
    innovation_norm: float = -0.7


def _sigmoid(x: float) -> float:
    return float(1.0 / (1.0 + np.exp(-np.clip(x, -60.0, 60.0))))


def _bounded(value: float, low: float = 0.0, high: float = 1.0) -> float:
    return float(np.clip(float(value), low, high))


def normalized_quality_vector(quality: VisualQuality) -> dict[str, float]:
    """Normalize raw quality cues to approximately ``[0, 1]`` features."""

    feature_count = _bounded(quality.feature_count / 150.0)
    mean_track_age = _bounded(quality.mean_track_age / 20.0)
    spatial_spread = _bounded(quality.spatial_spread)
    blur_score = _bounded(quality.blur_score)

    # Brightness is most reliable near mid-range exposure and less reliable
    # near saturation or darkness.
    brightness = _bounded(quality.brightness)
    brightness_balance = 1.0 - min(abs(brightness - 0.5) / 0.5, 1.0)

    flow_residual = _bounded(quality.flow_residual)
    innovation_norm = _bounded(quality.innovation_norm)

    return {
        "feature_count": feature_count,
        "mean_track_age": mean_track_age,
        "spatial_spread": spatial_spread,
        "blur_score": blur_score,
        "brightness_balance": brightness_balance,
        "flow_residual": flow_residual,
        "innovation_norm": innovation_norm,
    }


def visual_reliability(
    quality: VisualQuality,
    *,
    weights: ReliabilityWeights | None = None,
    minimum: float = 0.05,
    maximum: float = 0.99,
) -> float:
    """Estimate visual reliability ``rho`` in ``[minimum, maximum]``."""

    weights = weights or ReliabilityWeights()
    q = normalized_quality_vector(quality)
    logit = (
        weights.bias
        + weights.feature_count * q["feature_count"]
        + weights.mean_track_age * q["mean_track_age"]
        + weights.spatial_spread * q["spatial_spread"]
        + weights.blur_score * q["blur_score"]
        + weights.brightness_balance * q["brightness_balance"]
        + weights.flow_residual * q["flow_residual"]
        + weights.innovation_norm * q["innovation_norm"]
    )
    reliability = _sigmoid(logit)
    return _bounded(reliability, minimum, maximum)


def covariance_inflation(reliability: float, *, alpha: float = 9.0) -> float:
    """Return multiplicative covariance inflation from reliability."""

    rho = _bounded(reliability)
    if alpha < 0.0:
        raise ValueError("alpha must be non-negative")
    return float(1.0 + alpha * (1.0 - rho))


def adaptive_measurement_covariance(
    base_covariance: np.ndarray,
    reliability: float,
    *,
    alpha: float = 9.0,
) -> np.ndarray:
    """Inflate a visual measurement covariance according to reliability."""

    covariance = np.asarray(base_covariance, dtype=float)
    if covariance.ndim != 2 or covariance.shape[0] != covariance.shape[1]:
        raise ValueError("base_covariance must be a square matrix")
    return covariance * covariance_inflation(reliability, alpha=alpha)
