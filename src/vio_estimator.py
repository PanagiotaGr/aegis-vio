"""Initial AegisVIO estimator scaffold."""

from __future__ import annotations

import numpy as np

from src.ekf import ExtendedKalmanFilter
from src.reliability import VisualQuality, adaptive_measurement_covariance, visual_reliability
from src.uncertainty import uncertainty_score


class AegisVIOEstimator:
    """Small estimator wrapper combining state, covariance, and uncertainty.

    This is not yet a full visual-inertial odometry system. It provides the
    stable interface that later modules and ROS2 nodes will use.
    """

    def __init__(self) -> None:
        self.filter = ExtendedKalmanFilter(state_dim=6, covariance_scale=0.1)
        self.last_visual_reliability = 1.0
        self.last_measurement_inflation = 1.0

    @property
    def state(self) -> np.ndarray:
        return self.filter.x

    @property
    def covariance(self) -> np.ndarray:
        return self.filter.P

    def predict_constant_velocity(self, dt: float, process_noise: float = 1e-3) -> None:
        F = np.eye(6)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt
        Q = np.eye(6) * process_noise
        self.filter.predict(F, Q)

    def update_position(self, position_xyz: np.ndarray, measurement_noise: float = 0.05) -> None:
        H = np.zeros((3, 6))
        H[:, :3] = np.eye(3)
        R = np.eye(3) * measurement_noise**2
        self.filter.update(position_xyz, H, R)
        self.last_visual_reliability = 1.0
        self.last_measurement_inflation = 1.0

    def update_position_adaptive(
        self,
        position_xyz: np.ndarray,
        visual_quality: VisualQuality,
        *,
        measurement_noise: float = 0.05,
        inflation_alpha: float = 9.0,
    ) -> float:
        """Update position using reliability-aware visual covariance.

        Returns the visual reliability so experiments can log and correlate it
        with ATE/RPE/NEES/NIS.
        """

        H = np.zeros((3, 6))
        H[:, :3] = np.eye(3)
        base_R = np.eye(3) * measurement_noise**2
        reliability = visual_reliability(visual_quality)
        R = adaptive_measurement_covariance(base_R, reliability, alpha=inflation_alpha)
        self.filter.update(position_xyz, H, R)
        self.last_visual_reliability = reliability
        self.last_measurement_inflation = float(R[0, 0] / base_R[0, 0])
        return reliability

    def uncertainty_score(self, quality: float = 1.0) -> float:
        return uncertainty_score(self.filter.P[:3, :3], quality=quality)
