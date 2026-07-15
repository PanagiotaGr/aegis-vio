"""Error-state EKF scaffold for uncertainty-aware VIO."""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from aegis_vio.core.state import VIOState, quaternion_multiply, small_angle_quaternion


@dataclass
class IMUNoise:
    gyro: float = 1.5e-3
    accel: float = 2.0e-2
    gyro_bias: float = 1e-5
    accel_bias: float = 1e-4

    def covariance(self) -> np.ndarray:
        vals = [self.accel**2]*3 + [self.gyro**2]*3 + [self.gyro_bias**2]*3 + [self.accel_bias**2]*3
        return np.diag(vals)


class ErrorStateEKF:
    """15D EKF scaffold.

    Implemented: IMU propagation, covariance propagation, Joseph visual update,
    PSD stabilization, and quaternion normalization. Prototype: the visual
    measurement is a position-like residual, not a full reprojection backend.
    """

    def __init__(self, state: VIOState | None = None, gravity: np.ndarray | None = None, noise: IMUNoise | None = None):
        self.state = state or VIOState()
        self.gravity = np.array([0.0, 0.0, -9.81]) if gravity is None else np.asarray(gravity, dtype=float).reshape(3)
        self.noise = noise or IMUNoise()

    def propagate(self, accel_m: np.ndarray, gyro_m: np.ndarray, dt: float) -> VIOState:
        if dt <= 0:
            raise ValueError("dt must be positive")
        a = np.asarray(accel_m, dtype=float).reshape(3) - self.state.b_a
        w = np.asarray(gyro_m, dtype=float).reshape(3) - self.state.b_g
        self.state.p_wb = self.state.p_wb + self.state.v_wb * dt + 0.5 * (a + self.gravity) * dt**2
        self.state.v_wb = self.state.v_wb + (a + self.gravity) * dt
        self.state.q_wb = quaternion_multiply(self.state.q_wb, small_angle_quaternion(w * dt))
        F = np.eye(15)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 12:15] = -np.eye(3) * dt
        F[6:9, 9:12] = -np.eye(3) * dt
        G = np.zeros((15, 12))
        G[3:6, 0:3] = np.eye(3) * dt
        G[6:9, 3:6] = np.eye(3) * dt
        G[9:12, 6:9] = np.eye(3) * dt
        G[12:15, 9:12] = np.eye(3) * dt
        P = F @ self.state.covariance @ F.T + G @ self.noise.covariance() @ G.T
        self.state.covariance = self._stabilize_covariance(P)
        return self.state

    def visual_position_update(self, z_position: np.ndarray, R: np.ndarray) -> dict[str, float]:
        z = np.asarray(z_position, dtype=float).reshape(3)
        R = np.asarray(R, dtype=float).reshape(3, 3)
        H = np.zeros((3, 15))
        H[:, 0:3] = np.eye(3)
        innovation = z - self.state.p_wb
        S = H @ self.state.covariance @ H.T + R
        K = self.state.covariance @ H.T @ np.linalg.inv(S)
        self.state.inject_error(K @ innovation)
        identity = np.eye(15)
        self.state.covariance = self._stabilize_covariance((identity - K @ H) @ self.state.covariance @ (identity - K @ H).T + K @ R @ K.T)
        return {"nis": float(innovation.T @ np.linalg.inv(S) @ innovation), "innovation_norm": float(np.linalg.norm(innovation))}

    @staticmethod
    def _stabilize_covariance(P: np.ndarray) -> np.ndarray:
        P = 0.5 * (P + P.T)
        jitter = max(0.0, 1e-10 - float(np.min(np.linalg.eigvalsh(P))))
        return P + np.eye(P.shape[0]) * jitter
