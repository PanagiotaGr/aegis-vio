"""Uncertainty-aware navigation controller.

This module is the research core of AegisVIO: it converts estimator
uncertainty into a discrete navigation mode that can later be used by a robot
or ROS2 node.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class NavigationMode(str, Enum):
    NOMINAL = "nominal"
    CAUTIOUS = "cautious"
    RECOVERY = "recovery"
    HALT = "halt"


@dataclass
class ControllerConfig:
    cautious_threshold: float = 0.10
    recovery_threshold: float = 0.35
    hysteresis: float = 0.03
    nominal_speed: float = 1.0
    cautious_speed: float = 0.5
    recovery_speed: float = 0.2
    recovery_timeout_steps: int = 10

    def __post_init__(self) -> None:
        values = (
            self.cautious_threshold,
            self.recovery_threshold,
            self.hysteresis,
            self.nominal_speed,
            self.cautious_speed,
            self.recovery_speed,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Controller parameters must be finite")
        if not 0.0 <= self.cautious_threshold < self.recovery_threshold <= 1.0:
            raise ValueError("Thresholds must satisfy 0 <= cautious < recovery <= 1")
        if not 0.0 <= self.hysteresis < self.cautious_threshold:
            raise ValueError("hysteresis must be in [0, cautious_threshold)")
        if any(value < 0.0 for value in (self.nominal_speed, self.cautious_speed, self.recovery_speed)):
            raise ValueError("Speeds must be non-negative")
        if type(self.recovery_timeout_steps) is not int or self.recovery_timeout_steps < 1:
            raise ValueError("recovery_timeout_steps must be a positive integer")


class UncertaintyAwareController:
    """Threshold-and-hysteresis controller for uncertainty-aware autonomy."""

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.config = config or ControllerConfig()
        self.mode = NavigationMode.NOMINAL
        self._recovery_steps = 0

    def update(self, uncertainty_score: float) -> NavigationMode:
        c = self.config
        if self.mode == NavigationMode.HALT:
            return self.mode
        # A missing/invalid score is an estimator failure, not evidence that
        # the nominal state is safe. Recover conservatively and wait for a
        # subsequent finite update before relaxing the mode.
        if not math.isfinite(float(uncertainty_score)):
            self._recovery_steps += 1
            if self._recovery_steps >= c.recovery_timeout_steps:
                self.mode = NavigationMode.HALT
                return self.mode
            self.mode = NavigationMode.RECOVERY
            return self.mode
        if uncertainty_score >= c.recovery_threshold:
            self._recovery_steps += 1
            if self._recovery_steps >= c.recovery_timeout_steps:
                self.mode = NavigationMode.HALT
                return self.mode
        elif uncertainty_score < c.recovery_threshold - c.hysteresis:
            self._recovery_steps = 0
        if self.mode == NavigationMode.NOMINAL:
            if uncertainty_score >= c.recovery_threshold:
                self.mode = NavigationMode.RECOVERY
            elif uncertainty_score >= c.cautious_threshold:
                self.mode = NavigationMode.CAUTIOUS
        elif self.mode == NavigationMode.CAUTIOUS:
            if uncertainty_score >= c.recovery_threshold:
                self.mode = NavigationMode.RECOVERY
            elif uncertainty_score < c.cautious_threshold - c.hysteresis:
                self.mode = NavigationMode.NOMINAL
        else:
            if uncertainty_score < c.cautious_threshold - c.hysteresis:
                self.mode = NavigationMode.NOMINAL
            elif uncertainty_score < c.recovery_threshold - c.hysteresis:
                self.mode = NavigationMode.CAUTIOUS
        return self.mode

    def reset(self) -> None:
        """Explicitly clear a halt after an external recovery check."""
        self.mode = NavigationMode.NOMINAL
        self._recovery_steps = 0

    def speed_scale(self) -> float:
        if self.mode == NavigationMode.NOMINAL:
            return self.config.nominal_speed
        if self.mode == NavigationMode.CAUTIOUS:
            return self.config.cautious_speed
        if self.mode == NavigationMode.HALT:
            return 0.0
        return self.config.recovery_speed
