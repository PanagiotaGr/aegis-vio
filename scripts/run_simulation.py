"""Run deterministic synthetic AEGIS-VIO experiments.

This script intentionally produces synthetic outputs only. It does not report
public benchmark numbers and should not be cited as EuRoC/TUM-VI/KITTI evidence.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import Any, Iterable

import matplotlib.pyplot as plt
import numpy as np
import yaml

from aegis_vio.evaluation.simulation import SimulationConfig, generate_synthetic_sequence
from aegis_vio.frontend.quality import adaptive_measurement_covariance
from aegis_vio.navigation.risk import RiskPolicy
from aegis_vio.uncertainty.metrics import uncertainty_risk_score


def load_config(path: Path | None) -> dict[str, Any]:
    """Load a YAML experiment config."""
    if path is None:
        return {}
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError("config must be a YAML mapping")
    return data


def rows_from_sequence(config: SimulationConfig, risk_threshold: float) -> list[dict[str, float | str | bool]]:
    """Generate rows for a synthetic run."""
    seq = generate_synthetic_sequence(config)
    policy = RiskPolicy(slow_threshold=0.45, halt_threshold=risk_threshold)
    rows: list[dict[str, float | str | bool]] = []
    P = np.eye(15) * 1e-3
    base_R = np.eye(3) * config.camera_noise_m**2
    est = seq.visual_position[0].copy()
    for k in range(1, len(seq.timestamps)):
        q = float(seq.vision_quality[k])
        R = adaptive_measurement_covariance(base_R, q)
        P[:3, :3] += R * 0.02
        P += np.eye(15) * (1e-5 * config.imu_noise_scale + 5e-4 * (1.0 - q))
        innovation = seq.visual_position[k] - est
        est = 0.75 * est + 0.25 * seq.visual_position[k]
        innovation_score = float(innovation.T @ np.linalg.pinv(R) @ innovation)
        risk = uncertainty_risk_score(P, q, innovation_score=innovation_score, trace_scale=0.5)
        command = policy.command(risk, desired_speed_mps=1.0)
        err = est - seq.gt_position[k]
        rows.append(
            {
                "step": k,
                "time_s": float(seq.timestamps[k]),
                "gt_x": float(seq.gt_position[k, 0]),
                "gt_y": float(seq.gt_position[k, 1]),
                "gt_z": float(seq.gt_position[k, 2]),
                "est_x": float(est[0]),
                "est_y": float(est[1]),
                "est_z": float(est[2]),
                "err_x": float(err[0]),
                "err_y": float(err[1]),
                "err_z": float(err[2]),
                "cov_trace": float(np.trace(P)),
                "visual_quality": q,
                "innovation_score": innovation_score,
                "risk": risk,
                "failure_label": bool(seq.failure_label[k]),
                "mode": command.mode,
                "speed_mps": command.speed_mps,
                "safety_margin_m": command.safety_margin_m,
                "position_error_m": float(np.linalg.norm(err)),
            }
        )
    return rows


def write_csv(rows: Iterable[dict[str, float | str | bool]], path: Path) -> None:
    """Write experiment rows to CSV."""
    rows = list(rows)
    if not rows:
        raise ValueError("simulation produced no rows")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def plot_results(rows: list[dict[str, float | str | bool]], output_dir: Path) -> None:
    """Generate publication-style diagnostic plots from synthetic data."""
    output_dir.mkdir(parents=True, exist_ok=True)
    t = np.array([float(r["time_s"]) for r in rows])
    risk = np.array([float(r["risk"]) for r in rows])
    quality = np.array([float(r["visual_quality"]) for r in rows])
    error = np.array([float(r["position_error_m"]) for r in rows])
    cov_trace = np.array([float(r["cov_trace"]) for r in rows])
    gt = np.array([[float(r["gt_x"]), float(r["gt_y"])] for r in rows])
    est = np.array([[float(r["est_x"]), float(r["est_y"])] for r in rows])

    for name, values, ylabel, title in [
        ("risk_score", risk, "risk", "Risk score over time"),
        ("vision_quality", quality, "quality", "Vision quality over time"),
        ("ate_proxy", error, "position error [m]", "Synthetic position error"),
        ("covariance_trace", cov_trace, "trace(P)", "Covariance trace over time"),
    ]:
        plt.figure(figsize=(8, 4))
        plt.plot(t, values)
        plt.xlabel("time [s]")
        plt.ylabel(ylabel)
        plt.title(title)
        plt.tight_layout()
        plt.savefig(output_dir / f"{name}.png", dpi=180)
        plt.close()

    plt.figure(figsize=(6, 6))
    plt.plot(gt[:, 0], gt[:, 1], label="ground truth")
    plt.plot(est[:, 0], est[:, 1], label="estimated")
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.axis("equal")
    plt.legend()
    plt.title("Synthetic trajectory")
    plt.tight_layout()
    plt.savefig(output_dir / "trajectory.png", dpi=180)
    plt.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=Path("configs/synthetic_nominal.yaml"))
    parser.add_argument("--output_dir", type=Path, default=None)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    raw = load_config(args.config)
    experiment = raw.get("experiment", {})
    sim = raw.get("simulation", {})
    config = SimulationConfig(**sim)
    output_dir = args.output_dir or Path(experiment.get("output_dir", "results/synthetic_nominal"))
    risk_threshold = float(experiment.get("risk_threshold", 0.75))
    rows = rows_from_sequence(config, risk_threshold=risk_threshold)
    write_csv(rows, output_dir / "trajectory.csv")
    plot_results(rows, output_dir / "figures")
    mode_counts: dict[str, int] = {}
    for row in rows:
        mode = str(row["mode"])
        mode_counts[mode] = mode_counts.get(mode, 0) + 1
    print("AEGIS-VIO synthetic experiment complete")
    print(f"config:     {args.config}")
    print(f"output:     {output_dir}")
    print(f"rows:       {len(rows)}")
    print(f"max risk:   {max(float(r['risk']) for r in rows):.3f}")
    print(f"modes:      {mode_counts}")


if __name__ == "__main__":
    main()
