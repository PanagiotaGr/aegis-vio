"""Chronological loosely-coupled stereo/IMU prototype shared by ROS and replay."""
from __future__ import annotations

import numpy as np

from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.uncertainty.metrics import uncertainty_risk_score


class StereoInertial:
    def __init__(self, vo, ekf: ErrorStateEKF, adaptive=True, sigma_m=0.15):
        self.vo, self.ekf = vo, ekf
        self.adaptive, self.sigma_m = adaptive, sigma_m
        self.time_ns = None
        self.imu = None
        self.last_visual_ns = None
        self.visual_updates = 0
        self.quality = 0.0
        self.nis = None

    def advance(self, timestamp_ns):
        if self.time_ns is None or self.imu is None:
            return False
        dt = (int(timestamp_ns) - self.time_ns) * 1e-9
        if dt < 0:
            raise ValueError("Out-of-order sensor event")
        if dt > 0.25:
            raise ValueError("IMU gap exceeds 250 ms; reinitialization required")
        if dt:
            self.ekf.propagate(*self.imu, dt)
            self.time_ns = int(timestamp_ns)
        return True

    def push_imu(self, timestamp_ns, accel, gyro):
        self.advance(timestamp_ns)
        self.time_ns = int(timestamp_ns)
        self.imu = np.asarray(accel, float), np.asarray(gyro, float)

    def push_stereo(self, timestamp_ns, left, right):
        if not self.advance(timestamp_ns):
            return False
        pose, diag = self.vo.update(left, right)
        self.quality = min(1.0, diag["inliers"] / 50) * diag.get("inlier_ratio", 0.0)
        self.nis = None
        if pose is None:
            return False
        # Chained VO positions are correlated. This conservative heuristic R
        # does not model those correlations; consistency is not guaranteed.
        inflation = 1 + 12 * (1 - self.quality) if self.adaptive else 1.0
        R = np.eye(3) * self.sigma_m**2 * inflation
        self.nis = self.ekf.visual_position_update(pose[:3, 3], R)["nis"]
        self.last_visual_ns = int(timestamp_ns)
        self.visual_updates += 1
        return True

    def risk(self):
        if self.last_visual_ns is None or self.time_ns is None:
            return 1.0
        age = (self.time_ns - self.last_visual_ns) * 1e-9
        if age > 0.5:
            return 1.0
        score = uncertainty_risk_score(
            self.ekf.state.position_covariance, self.quality,
            innovation_score=0 if self.nis is None else self.nis / 3,
            trace_scale=0.1,
        )
        return max(score, min(1.0, age / 0.5))
