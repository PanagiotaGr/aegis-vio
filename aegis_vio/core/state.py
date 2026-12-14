"""Core state containers for AEGIS-VIO."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


def normalize_quaternion(q: np.ndarray) -> np.ndarray:
    """Return a unit quaternion in [w, x, y, z] order."""
    q = np.asarray(q, dtype=float).reshape(4)
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("Cannot normalize near-zero quaternion")
    q = q / n
    if q[0] < 0:
        q = -q
    return q


def quaternion_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product for quaternions in [w, x, y, z]."""
    aw, ax, ay, az = normalize_quaternion(a)
    bw, bx, by, bz = normalize_quaternion(b)
    return normalize_quaternion(np.array([
        aw*bw - ax*bx - ay*by - az*bz,
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
    ]))


def small_angle_quaternion(delta_theta: np.ndarray) -> np.ndarray:
    """Convert a small rotation vector to a quaternion."""
    d = np.asarray(delta_theta, dtype=float).reshape(3)
    angle = np.linalg.norm(d)
    if angle < 1e-12:
        return normalize_quaternion(np.array([1.0, 0.5*d[0], 0.5*d[1], 0.5*d[2]]))
    axis = d / angle
    half = 0.5 * angle
    return normalize_quaternion(np.r_[np.cos(half), axis * np.sin(half)])


@dataclass
class VIOState:
    """Nominal visual-inertial state.

    Attributes:
        p_wb: Body position in the world frame.
        v_wb: Body velocity in the world frame.
        q_wb: Body orientation as quaternion [w, x, y, z].
        b_g: Gyroscope bias.
        b_a: Accelerometer bias.
        covariance: 15x15 error-state covariance for [dp, dv, dtheta, dbg, dba].
    """
    p_wb: np.ndarray = field(default_factory=lambda: np.zeros(3))
    v_wb: np.ndarray = field(default_factory=lambda: np.zeros(3))
    q_wb: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    b_g: np.ndarray = field(default_factory=lambda: np.zeros(3))
    b_a: np.ndarray = field(default_factory=lambda: np.zeros(3))
    covariance: np.ndarray = field(default_factory=lambda: np.eye(15) * 1e-3)

    def __post_init__(self) -> None:
        self.p_wb = np.asarray(self.p_wb, dtype=float).reshape(3)
        self.v_wb = np.asarray(self.v_wb, dtype=float).reshape(3)
        self.q_wb = normalize_quaternion(self.q_wb)
        self.b_g = np.asarray(self.b_g, dtype=float).reshape(3)
        self.b_a = np.asarray(self.b_a, dtype=float).reshape(3)
        self.covariance = np.asarray(self.covariance, dtype=float).reshape(15, 15)
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    @property
    def position_covariance(self) -> np.ndarray:
        """Return the 3x3 marginal position covariance."""
        return self.covariance[:3, :3]

    def inject_error(self, dx: np.ndarray) -> None:
        """Inject a 15D error-state correction into the nominal state."""
        dx = np.asarray(dx, dtype=float).reshape(15)
        self.p_wb += dx[0:3]
        self.v_wb += dx[3:6]
        self.q_wb = quaternion_multiply(self.q_wb, small_angle_quaternion(dx[6:9]))
        self.b_g += dx[9:12]
        self.b_a += dx[12:15]
