"""Risk-aware navigation scaffold driven by estimator uncertainty."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RiskCommand:
    """Navigation command produced from estimator risk."""

    mode: str
    speed_scale: float
    safety_margin_scale: float
    relocalization_requested: bool
    speed_mps: float
    safety_margin_m: float


@dataclass(frozen=True)
class RiskPolicy:
    """Threshold policy for uncertainty-aware navigation behavior.

    The policy is intentionally simple: it is a scaffold for planners, not a
    certified safety controller.
    """

    slow_threshold: float = 0.35
    halt_threshold: float = 0.75
    min_speed_scale: float = 0.15
    max_safety_margin_scale: float = 2.5
    nominal_safety_margin_m: float = 0.5

    @property
    def cautious_threshold(self) -> float:
        """Backward-compatible alias."""
        return self.slow_threshold

    @property
    def max_safety_margin(self) -> float:
        """Backward-compatible alias."""
        return self.max_safety_margin_scale

    def command(self, risk_score: float, desired_speed_mps: float = 1.0) -> RiskCommand:
        """Map risk in ``[0, 1]`` to a velocity/safety-margin command."""
        return risk_aware_command(risk_score, self, desired_speed_mps=desired_speed_mps)


def risk_aware_command(
    risk_score: float,
    policy: RiskPolicy | None = None,
    desired_speed_mps: float = 1.0,
) -> RiskCommand:
    """Convert a risk score to a conservative navigation command."""
    policy = policy or RiskPolicy()
    r = max(0.0, min(float(risk_score), 1.0))
    if r >= policy.halt_threshold:
        return RiskCommand(
            "HALT",
            0.0,
            policy.max_safety_margin_scale,
            True,
            0.0,
            policy.nominal_safety_margin_m * policy.max_safety_margin_scale,
        )
    if r >= policy.slow_threshold:
        span = policy.halt_threshold - policy.slow_threshold
        alpha = (r - policy.slow_threshold) / max(span, 1e-12)
        scale = max(policy.min_speed_scale, 1.0 - alpha)
        margin_scale = 1.0 + alpha * (policy.max_safety_margin_scale - 1.0)
        return RiskCommand(
            "CAUTIOUS",
            scale,
            margin_scale,
            False,
            desired_speed_mps * scale,
            policy.nominal_safety_margin_m * margin_scale,
        )
    return RiskCommand("NORMAL", 1.0, 1.0, False, desired_speed_mps, policy.nominal_safety_margin_m)
