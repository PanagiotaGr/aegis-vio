"""Risk-aware navigation scaffold driven by estimator uncertainty."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RiskPolicy:
    cautious_threshold: float = 0.35
    halt_threshold: float = 0.75
    min_speed_scale: float = 0.15
    max_safety_margin: float = 2.5


@dataclass(frozen=True)
class RiskCommand:
    mode: str
    speed_scale: float
    safety_margin_scale: float
    relocalization_requested: bool


def risk_aware_command(risk_score: float, policy: RiskPolicy | None = None) -> RiskCommand:
    policy = policy or RiskPolicy()
    r = max(0.0, min(float(risk_score), 1.0))
    if r >= policy.halt_threshold:
        return RiskCommand("HALT", 0.0, policy.max_safety_margin, True)
    if r >= policy.cautious_threshold:
        span = policy.halt_threshold - policy.cautious_threshold
        alpha = (r - policy.cautious_threshold) / max(span, 1e-12)
        scale = max(policy.min_speed_scale, 1.0 - alpha)
        margin = 1.0 + alpha * (policy.max_safety_margin - 1.0)
        return RiskCommand("CAUTIOUS", scale, margin, False)
    return RiskCommand("NORMAL", 1.0, 1.0, False)
