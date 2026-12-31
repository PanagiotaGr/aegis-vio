"""Risk-aware navigation scaffold driven by estimator uncertainty."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from aegis_vio.uncertainty.calibration import RiskCalibration


@dataclass(frozen=True)
class RiskPolicy:
    cautious_threshold: float = 0.35
    halt_threshold: float = 0.75
    min_speed_scale: float = 0.15
    max_safety_margin: float = 2.5

    def __post_init__(self) -> None:
        values = (
            self.cautious_threshold,
            self.halt_threshold,
            self.min_speed_scale,
            self.max_safety_margin,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Risk policy parameters must be finite")
        if not 0.0 <= self.cautious_threshold < self.halt_threshold <= 1.0:
            raise ValueError("Risk thresholds must satisfy 0 <= cautious < halt <= 1")
        if not 0.0 <= self.min_speed_scale <= 1.0:
            raise ValueError("min_speed_scale must be in [0, 1]")
        if self.max_safety_margin < 1.0:
            raise ValueError("max_safety_margin must be at least 1")


@dataclass(frozen=True)
class RiskCommand:
    mode: str
    speed_scale: float
    safety_margin_scale: float
    relocalization_requested: bool


def risk_aware_command(
    risk_score: float,
    policy: RiskPolicy | None = None,
    calibration: RiskCalibration | None = None,
) -> RiskCommand:
    policy = policy or RiskPolicy()
    r = float(risk_score)
    # Missing or non-finite uncertainty must never authorize motion. This is
    # deliberately fail-closed because callers may receive NaN after a failed
    # sensor update or an invalid covariance calculation.
    if not math.isfinite(r):
        return RiskCommand("HALT", 0.0, policy.max_safety_margin, True)
    r = max(0.0, min(r, 1.0))
    if calibration is not None:
        r = float(calibration.predict(np.array([r]))[0])
    if r >= policy.halt_threshold:
        return RiskCommand("HALT", 0.0, policy.max_safety_margin, True)
    if r >= policy.cautious_threshold:
        span = policy.halt_threshold - policy.cautious_threshold
        alpha = (r - policy.cautious_threshold) / max(span, 1e-12)
        scale = max(policy.min_speed_scale, 1.0 - alpha)
        margin = 1.0 + alpha * (policy.max_safety_margin - 1.0)
        return RiskCommand("CAUTIOUS", scale, margin, False)
    return RiskCommand("NORMAL", 1.0, 1.0, False)
