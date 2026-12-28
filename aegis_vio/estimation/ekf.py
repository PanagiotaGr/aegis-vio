"""15D right-error ESKF with a position-observation research interface."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import warnings
from scipy.linalg import expm

from aegis_vio.core.state import VIOState, quaternion_multiply, small_angle_quaternion


def skew(v: np.ndarray) -> np.ndarray:
    x, y, z = np.asarray(v, dtype=float).reshape(3)
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    """Body-to-world rotation from a unit Hamilton quaternion [w,x,y,z]."""
    w, x, y, z = q
    v = np.array([x, y, z])
    return np.eye(3) + 2 * w * skew(v) + 2 * skew(v) @ skew(v)


def discretize_van_loan(A, L, Qc, dt):
    """Reference discretization for a frozen continuous-time linear model."""
    A, L, Qc = (np.asarray(x, dtype=float) for x in (A, L, Qc))
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be finite and positive")
    if not all(np.isfinite(x).all() for x in (A, L, Qc)):
        raise ValueError("Discretization inputs must be finite")
    n = A.shape[0]
    W = L @ Qc @ L.T
    E = expm(np.block([[A, W], [np.zeros((n, n)), -A.T]]) * dt)
    F = E[:n, :n]
    Qd = E[:n, n:] @ F.T
    return F, 0.5 * (Qd + Qd.T)


@dataclass
class IMUNoise:
    """Continuous-time white-noise and bias random-walk density amplitudes."""

    gyro: float = 1.5e-3
    accel: float = 2.0e-2
    gyro_bias: float = 1e-5
    accel_bias: float = 1e-4

    def covariance(self) -> np.ndarray:
        vals = [self.accel, self.gyro, self.gyro_bias, self.accel_bias]
        if not np.all(np.isfinite(vals)) or min(vals) < 0:
            raise ValueError("Noise densities must be finite and nonnegative")
        return np.diag(np.repeat(np.square(vals), 3))


class ErrorStateEKF:
    """Inertial propagation and position-like updates (not camera reprojection VIO)."""

    def __init__(
        self, state: VIOState | None = None, gravity: np.ndarray | None = None,
        noise: IMUNoise | None = None,
    ):
        self.state = state or VIOState()
        self.gravity = (
            np.array([0.0, 0.0, -9.81]) if gravity is None
            else np.asarray(gravity, dtype=float).reshape(3)
        )
        self.noise = noise or IMUNoise()
        self.last_transition = np.eye(15)
        if not np.all(np.isfinite(self.gravity)):
            raise ValueError("Gravity must be finite")

    def propagate(self, accel_m: np.ndarray, gyro_m: np.ndarray, dt: float) -> VIOState:
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and positive")
        s = self.state
        a = np.asarray(accel_m, dtype=float).reshape(3) - s.b_a
        w = np.asarray(gyro_m, dtype=float).reshape(3) - s.b_g
        if not np.all(np.isfinite(a)) or not np.all(np.isfinite(w)):
            raise ValueError("IMU measurements must be finite")
        Qc = self.noise.covariance()
        q_mid = quaternion_multiply(s.q_wb, small_angle_quaternion(w * dt / 2))
        R = rotation_matrix(q_mid)
        a_world = R @ a + self.gravity

        # Right-multiplicative attitude error; p,v are world-frame errors.
        A = np.zeros((15, 15))
        A[0:3, 3:6] = np.eye(3)
        A[3:6, 6:9] = -R @ skew(a)
        A[3:6, 12:15] = -R
        A[6:9, 6:9] = -skew(w)
        A[6:9, 9:12] = -np.eye(3)
        L = np.zeros((15, 12))
        L[3:6, 0:3] = -R
        L[6:9, 3:6] = -np.eye(3)
        L[9:12, 6:9] = np.eye(3)
        L[12:15, 9:12] = np.eye(3)
        # Second-order transition and trapezoidal integration of process noise.
        Adt = A * dt
        F = np.eye(15) + Adt + 0.5 * Adt @ Adt
        W = L @ Qc @ L.T
        Qd = 0.5 * dt * (W + F @ W @ F.T)
        P = self._stabilize_covariance(F @ s.covariance @ F.T + Qd)

        s.p_wb = s.p_wb + s.v_wb * dt + 0.5 * a_world * dt**2
        s.v_wb = s.v_wb + a_world * dt
        s.q_wb = quaternion_multiply(s.q_wb, small_angle_quaternion(w * dt))
        s.covariance = P
        self.last_transition = F.copy()
        return s

    def visual_position_update(self, z_position: np.ndarray, R: np.ndarray) -> dict[str, float]:
        """Fuse a world-frame position observation and return pre-update NIS."""
        z = np.asarray(z_position, dtype=float).reshape(3)
        R = np.asarray(R, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(z)) or not np.all(np.isfinite(R)):
            raise ValueError("Position and measurement covariance must be finite")
        if not np.allclose(R, R.T) or np.min(np.linalg.eigvalsh(R)) <= 0:
            raise ValueError("Measurement covariance must be symmetric positive definite")
        H = np.zeros((3, 15))
        H[:, 0:3] = np.eye(3)
        P = self.state.covariance
        innovation = z - self.state.p_wb
        S = H @ P @ H.T + R
        K = np.linalg.solve(S, H @ P).T
        dx = K @ innovation
        nis = float(innovation @ np.linalg.solve(S, innovation))
        I_KH = np.eye(15) - K @ H
        P = I_KH @ P @ I_KH.T + K @ R @ K.T
        # First-order covariance reset after right attitude-error injection.
        reset = np.eye(15)
        reset[6:9, 6:9] -= 0.5 * skew(dx[6:9])
        P = self._stabilize_covariance(reset @ P @ reset.T)
        self.state.inject_error(dx)
        self.state.covariance = P
        return {"nis": nis, "innovation_norm": float(np.linalg.norm(innovation))}

    @staticmethod
    def _stabilize_covariance(P: np.ndarray) -> np.ndarray:
        if not np.isfinite(P).all():
            raise ValueError("Covariance must be finite")
        P = 0.5 * (P + P.T)
        eigenvalues = np.linalg.eigvalsh(P)
        minimum = float(eigenvalues[0])
        scale = max(1.0, float(np.max(np.abs(eigenvalues))))
        if minimum < -1e-10 * scale:
            warnings.warn(
                f"Covariance PSD violation: min eigenvalue={minimum:.6e}; "
                f"diagonal correction={1e-10 - minimum:.6e}",
                RuntimeWarning, stacklevel=2,
            )
        jitter = max(0.0, 1e-10 - minimum)
        return P + np.eye(P.shape[0]) * jitter
