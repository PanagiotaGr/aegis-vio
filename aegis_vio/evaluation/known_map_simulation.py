"""Seeded camera-feature and inertial simulation with a known landmark map."""
from __future__ import annotations

import numpy as np

from aegis_vio.core.state import VIOState, small_angle_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise, rotation_matrix
from aegis_vio.estimation.reprojection import projection, update_known_landmarks
from aegis_vio.evaluation.metrics import ate_rmse
from aegis_vio.uncertainty.metrics import nees


def simulate_known_map(seed, steps=200, dt=0.02):
    """Use identical IMU and projected feature observations for both filters.

    Perfect map/associations, pinhole camera, known initial pose; no image
    rendering, no estimated landmarks, no extrinsic or timing uncertainty.
    """
    if steps < 40 or not np.isfinite(dt) or dt <= 0:
        raise ValueError("Require at least 40 steps and finite positive dt")
    rng = np.random.default_rng(seed)
    points = rng.uniform([-2, -2, 4], [2, 2, 8], size=(24, 3))
    intrinsics = np.array([300., 300., 320., 240.])
    T_bc = np.eye(4)
    T_bc[0, 3] = 0.05
    a = np.array([0.12, 0.04, 0])
    yaw = 0.15
    noise = IMUNoise(gyro=0.002, accel=0.03)
    filters = {m: ErrorStateEKF(noise=noise) for m in ("fixed", "adaptive")}
    rows = {m: [] for m in filters}
    for k in range(1, steps + 1):
        t = k * dt
        truth = VIOState(p_wb=0.5 * a * t**2,
                         q_wb=small_angle_quaternion(np.array([0, 0, yaw * t])))
        mid = small_angle_quaternion(np.array([0, 0, yaw * (t - dt / 2)]))
        accel = rotation_matrix(mid).T @ (a + np.array([0, 0, 9.81]))
        accel += rng.normal(0, noise.accel / np.sqrt(dt), 3)
        gyro = np.array([0, 0, yaw]) + rng.normal(0, noise.gyro / np.sqrt(dt), 3)
        degraded = steps // 4 <= k < steps // 2
        dropout = 3 * steps // 4 <= k < 7 * steps // 8
        visible = []
        observed = []
        if k % 5 == 0 and not dropout:
            for point in points:
                pixel, _ = projection(truth, point, intrinsics, T_bc)
                if (0 <= pixel[0] < 640 and 0 <= pixel[1] < 480
                        and (not degraded or rng.random() < 0.55)):
                    visible.append(point)
                    observed.append(pixel + rng.normal(0, 5.0 if degraded else 1.0, 2))
        # Count-based quality proxy, not a noise oracle. Same observations in both filters.
        quality = min(1.0, len(visible) / 20) if k % 5 == 0 else None
        for method, ekf in filters.items():
            state = ekf.propagate(accel, gyro, dt)
            diagnostic = None
            if len(visible) >= 4:
                sigma = np.sqrt(1 + 20 * (1 - quality)) if method == "adaptive" else 1.0
                diagnostic = update_known_landmarks(
                    ekf, visible, observed, intrinsics, T_bc, sigma
                )
            err = state.p_wb - truth.p_wb
            row = {
                "step": k, "time_s": t, "degraded": degraded, "dropout": dropout,
                "feature_count": len(visible), "quality": quality,
                "gt_x": float(truth.p_wb[0]), "gt_y": float(truth.p_wb[1]),
                "gt_z": float(truth.p_wb[2]), "est_x": float(state.p_wb[0]),
                "est_y": float(state.p_wb[1]), "est_z": float(state.p_wb[2]),
                "position_error_m": float(np.linalg.norm(err)),
                "position_nees_3d": nees(err, state.position_covariance),
                "nis_per_dof": diagnostic["nis"] / diagnostic["dof"] if diagnostic else None,
            }
            rows[method].append(row)
    metrics = {}
    for name, trajectory in rows.items():
        gt = np.array([[r["gt_" + axis] for axis in "xyz"] for r in trajectory])
        est = np.array([[r["est_" + axis] for axis in "xyz"] for r in trajectory])
        valid_nis = [r["nis_per_dof"] for r in trajectory if r["nis_per_dof"] is not None]
        metrics[name] = {
            "ate_rmse_m_unaligned": ate_rmse(est, gt),
            "mean_position_nees_3d": float(np.mean([r["position_nees_3d"] for r in trajectory])),
            "mean_frame_nis_per_dof": float(np.mean(valid_nis)) if valid_nis else None,
            "camera_updates": len(valid_nis),
        }
    return {"seed": seed, "steps": steps, "dt_s": dt, "rows": rows, "metrics": metrics}
