"""Known-map pinhole reprojection observations for the right-error ESKF.

Known landmarks and associations are supplied externally; this is localization,
not an unknown-map VIO/MSCKF backend.
"""
from __future__ import annotations

import numpy as np

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF, rotation_matrix, skew


def projection(state: VIOState, point_w, intrinsics, T_bc):
    """Project one point and return its 2x15 right-error Jacobian.

    T_bc maps camera coordinates into body coordinates. Intrinsics are
    [fx, fy, cx, cy]; observations must be undistorted.
    """
    R_wb = rotation_matrix(state.q_wb)
    R_cb = T_bc[:3, :3].T
    b = R_wb.T @ (np.asarray(point_w) - state.p_wb)
    c = R_cb @ (b - T_bc[:3, 3])
    x, y, z = c
    if not np.isfinite(c).all() or z <= 1e-6:
        raise ValueError("Landmark is behind the camera or invalid")
    fx, fy, cx, cy = intrinsics
    pixel = np.array([fx * x / z + cx, fy * y / z + cy])
    J = np.array([[fx / z, 0, -fx * x / z**2], [0, fy / z, -fy * y / z**2]])
    H = np.zeros((2, 15))
    H[:, :3] = -J @ R_cb @ R_wb.T
    H[:, 6:9] = J @ R_cb @ skew(b)
    return pixel, H


def update_known_landmarks(ekf: ErrorStateEKF, points, pixels, intrinsics, T_bc, sigma_px):
    """Jointly fuse independent pixel noise for a single camera frame."""
    points, pixels = np.asarray(points, float), np.asarray(pixels, float)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 4
            or pixels.shape != (len(points), 2) or not np.isfinite(pixels).all()):
        raise ValueError("Expected at least four paired 3D points and finite 2D pixels")
    if not np.isfinite(sigma_px) or sigma_px <= 0:
        raise ValueError("Pixel noise must be finite and positive")
    predictions = [projection(ekf.state, p, intrinsics, T_bc) for p in points]
    H = np.vstack([h for _, h in predictions])
    r = (pixels - np.stack([u for u, _ in predictions])).ravel()
    R = np.eye(len(r)) * sigma_px**2
    P = ekf.state.covariance
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T
    dx = K @ r
    nis = float(r @ np.linalg.solve(S, r))
    I_KH = np.eye(15) - K @ H
    post = I_KH @ P @ I_KH.T + K @ R @ K.T
    reset = np.eye(15)
    reset[6:9, 6:9] -= 0.5 * skew(dx[6:9])
    ekf.state.inject_error(dx)
    ekf.state.covariance = ekf._stabilize_covariance(reset @ post @ reset.T)
    return {"nis": nis, "dof": len(r), "pixel_rmse": float(np.sqrt(np.mean(r**2)))}
