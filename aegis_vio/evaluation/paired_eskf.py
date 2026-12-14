"""Paired synthetic ESKF experiment, not a camera or robot benchmark."""
from __future__ import annotations

import numpy as np

from aegis_vio.core.state import VIOState, small_angle_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise, rotation_matrix
from aegis_vio.evaluation.metrics import ate_rmse, rpe_rmse
from aegis_vio.frontend.quality import adaptive_measurement_covariance
from aegis_vio.navigation.risk import risk_aware_command
from aegis_vio.uncertainty.metrics import nees, uncertainty_risk_score


def run_paired(seed: int, steps: int = 300, dt: float = 0.02) -> dict:
    """Compare fixed and adaptive R on shared IMU and position observations.

    Ground truth defines a constant world acceleration and constant yaw rate.
    Position observations are synthetic proxies; no camera is simulated.
    Quality controls observation noise and a separate interval of dropout.
    Neither estimator receives truth or the realized measurement error.
    """
    if steps < 20 or not np.isfinite(dt) or dt <= 0:
        raise ValueError("Require at least 20 steps and finite positive dt")
    rng = np.random.default_rng(seed)
    noise = IMUNoise(gyro=0.002, accel=0.03)
    base_sigma = 0.05
    base_R = np.eye(3) * base_sigma**2
    acceleration = np.array([0.3, 0.1, 0.0])
    yaw_rate = 0.2
    filters = {name: ErrorStateEKF(VIOState(), noise=noise)
               for name in ("fixed", "adaptive")}
    rows = {name: [] for name in filters}
    for k in range(1, steps + 1):
        t = k * dt
        truth = 0.5 * acceleration * t**2
        q_mid = small_angle_quaternion(np.array([0, 0, yaw_rate * (t - dt / 2)]))
        R_mid = rotation_matrix(q_mid)
        accel = R_mid.T @ (acceleration + np.array([0, 0, 9.81]))
        accel += rng.normal(0, noise.accel / np.sqrt(dt), 3)
        gyro = np.array([0, 0, yaw_rate]) + rng.normal(0, noise.gyro / np.sqrt(dt), 3)
        degraded = steps // 4 <= k < steps // 2
        dropout = 3 * steps // 4 <= k < 7 * steps // 8
        quality = 0.0 if dropout else (0.15 if degraded else 1.0)
        # Independent generation law: R adaptation is not set equal to true noise.
        sigma = base_sigma * (5.0 if degraded else 1.0)
        position = truth + rng.normal(0, sigma, 3)
        observed = k % 5 == 0 and not dropout

        for name, ekf in filters.items():
            state = ekf.propagate(accel, gyro, dt)
            nis_value = None
            if observed:
                R = (adaptive_measurement_covariance(base_R, quality)
                     if name == "adaptive" else base_R)
                nis_value = ekf.visual_position_update(position, R)["nis"]
            # No invented innovation when observations are absent; quality and P
            # still contribute to the diagnostic score. This is not a probability.
            risk = uncertainty_risk_score(
                state.position_covariance, quality,
                innovation_score=0.0 if nis_value is None else nis_value / 3,
                trace_scale=0.03,
            )
            command = risk_aware_command(risk)
            error = state.p_wb - truth
            row = {
                "step": k, "time_s": t, "quality": quality,
                "position_observed": observed, "dropout": dropout,
                "gt_x": float(truth[0]), "gt_y": float(truth[1]), "gt_z": float(truth[2]),
                "est_x": float(state.p_wb[0]), "est_y": float(state.p_wb[1]),
                "est_z": float(state.p_wb[2]), "position_error_m": float(np.linalg.norm(error)),
                "position_nees_3d": nees(error, state.position_covariance),
                "nis_3d": nis_value, "risk_score": risk, "mode": command.mode,
                "speed_scale": command.speed_scale,
            }
            for i, a in enumerate("xyz"):
                for j, b in enumerate("xyz"):
                    row["cov_" + a + b] = float(state.position_covariance[i, j])
            rows[name].append(row)
    summaries = {}
    for name, trajectory in rows.items():
        gt = np.array([[r["gt_" + a] for a in "xyz"] for r in trajectory])
        est = np.array([[r["est_" + a] for a in "xyz"] for r in trajectory])
        observed_nis = [r["nis_3d"] for r in trajectory if r["nis_3d"] is not None]
        summaries[name] = {
            "ate_rmse_m_unaligned": ate_rmse(est, gt),
            "translation_increment_rmse_m": rpe_rmse(est, gt),
            "mean_position_nees_3d": float(np.mean([r["position_nees_3d"] for r in trajectory])),
            "mean_nis_3d": float(np.mean(observed_nis)) if observed_nis else None,
            "observations": len(observed_nis),
            "halt_samples": sum(r["mode"] == "HALT" for r in trajectory),
        }
    return {"seed": seed, "steps": steps, "dt_s": dt, "rows": rows, "metrics": summaries}
