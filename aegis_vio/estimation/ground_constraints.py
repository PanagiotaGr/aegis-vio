"""Simulation-only differential-drive motion constraints; not generic MAV VIO."""
from __future__ import annotations

import numpy as np

from aegis_vio.estimation.ekf import rotation_matrix, skew


def lateral_vertical_model(state):
    """Body-frame v_y,v_z and their right-error Jacobian."""
    R = rotation_matrix(state.q_wb)
    body = R.T @ state.v_wb
    H = np.zeros((2, 15))
    H[:, 3:6] = R.T[1:, :]
    H[:, 6:9] = skew(body)[1:, :]
    return body[1:], H


def update_ground_velocity(ekf, sigma_lateral=.12, sigma_vertical=.08, gate=9.21034):
    """Fuse soft no-slip/level-ground body-velocity constraints with a NIS gate."""
    params = np.asarray([sigma_lateral, sigma_vertical, gate], float)
    if not np.isfinite(params).all() or np.any(params <= 0):
        raise ValueError("Invalid ground constraint noise or gate")
    s = ekf.state
    z, H = lateral_vertical_model(s)
    r = -z
    P = s.covariance
    R = np.diag(params[:2]**2)
    S = H @ P @ H.T+R
    nis = float(r @ np.linalg.solve(S, r))
    if not np.isfinite(nis) or nis > gate:
        return {"updated": False, "nis": nis}
    K = np.linalg.solve(S, H @ P).T
    dx = K @ r
    M = np.eye(15)-K @ H
    post = M @ P @ M.T+K @ R @ K.T
    reset = np.eye(15)
    reset[6:9, 6:9] -= .5*skew(dx[6:9])
    s.inject_error(dx)
    s.covariance = ekf._stabilize_covariance(reset @ post @ reset.T)
    return {"updated": True, "nis": nis}


def stationary_biases(accel, gyro, expected_specific_force):
    """Estimate biases under the explicit known-stationary startup assumption."""
    a, w, expected = (np.asarray(x, float) for x in (accel, gyro, expected_specific_force))
    if (a.ndim != 2 or a.shape[1] != 3 or len(a) < 30 or w.shape != a.shape
            or expected.shape != (3,) or not np.isfinite(a).all()
            or not np.isfinite(w).all() or not np.isfinite(expected).all()):
        raise ValueError("Invalid stationary startup sample block")
    mean_a, mean_w = a.mean(axis=0), w.mean(axis=0)
    if (np.linalg.norm(mean_a-expected) > .5 or np.linalg.norm(mean_w) > .05
            or np.linalg.norm(a.std(axis=0)) > .15
            or np.linalg.norm(w.std(axis=0)) > .02):
        raise ValueError("Stationary startup assumption not supported by IMU")
    return mean_a-expected, mean_w
