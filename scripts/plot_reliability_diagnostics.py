"""Generate paper-style reliability diagnostic figures.

The script reads a trajectory/evaluation CSV produced by ``run_simulation.py``
or another AEGIS-VIO experiment and exports figures for reliability-aware
analysis.

Example:
    python scripts/plot_reliability_diagnostics.py \
      --csv results/simulation/trajectory.csv \
      --output_dir results/simulation/figures
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

REQUIRED_COLUMNS = ["est_x", "est_y", "gt_x", "gt_y"]


def _require_columns(df: pd.DataFrame, columns: list[str]) -> None:
    missing = [column for column in columns if column not in df.columns]
    if missing:
        raise ValueError(f"missing required columns: {', '.join(missing)}")


def _time_axis(df: pd.DataFrame) -> np.ndarray:
    if "time_s" in df.columns:
        return df["time_s"].to_numpy(dtype=float)
    return np.arange(len(df), dtype=float)


def _position_error(df: pd.DataFrame) -> np.ndarray:
    if "position_error_m" in df.columns:
        return df["position_error_m"].to_numpy(dtype=float)
    est = df[["est_x", "est_y"]].to_numpy(dtype=float)
    gt = df[["gt_x", "gt_y"]].to_numpy(dtype=float)
    return np.linalg.norm(est - gt, axis=1)


def _save(fig: plt.Figure, output_dir: Path, stem: str, dpi: int) -> list[Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    paths = [output_dir / f"{stem}.png", output_dir / f"{stem}.pdf"]
    for path in paths:
        fig.savefig(path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    return paths


def plot_reliability_vs_error(df: pd.DataFrame, output_dir: Path, *, dpi: int = 300) -> list[Path]:
    _require_columns(df, ["visual_reliability"])
    t = _time_axis(df)
    error = _position_error(df)
    reliability = df["visual_reliability"].to_numpy(dtype=float)

    fig, ax1 = plt.subplots(figsize=(7.0, 3.2))
    ax1.plot(t, reliability, label="visual reliability ρ")
    ax1.set_xlabel("time [s]" if "time_s" in df.columns else "frame")
    ax1.set_ylabel("reliability ρ")
    ax1.set_ylim(-0.05, 1.05)

    ax2 = ax1.twinx()
    ax2.plot(t, error, linestyle="--", label="position error")
    ax2.set_ylabel("position error [m]")

    lines = ax1.get_lines() + ax2.get_lines()
    labels = [line.get_label() for line in lines]
    ax1.legend(lines, labels, loc="upper right")
    ax1.set_title("Reliability versus localization error")
    fig.tight_layout()
    return _save(fig, output_dir, "reliability_vs_error", dpi)


def plot_measurement_inflation(df: pd.DataFrame, output_dir: Path, *, dpi: int = 300) -> list[Path]:
    _require_columns(df, ["measurement_inflation"])
    t = _time_axis(df)
    inflation = df["measurement_inflation"].to_numpy(dtype=float)

    fig, ax = plt.subplots(figsize=(7.0, 3.2))
    ax.plot(t, inflation, label="adaptive R inflation")
    ax.axhline(1.0, linestyle="--", label="baseline R")
    ax.set_xlabel("time [s]" if "time_s" in df.columns else "frame")
    ax.set_ylabel("multiplicative factor")
    ax.set_title("Reliability-aware measurement covariance")
    ax.legend(loc="upper right")
    fig.tight_layout()
    return _save(fig, output_dir, "measurement_inflation", dpi)


def plot_trajectory(df: pd.DataFrame, output_dir: Path, *, dpi: int = 300) -> list[Path]:
    _require_columns(df, REQUIRED_COLUMNS)

    fig, ax = plt.subplots(figsize=(4.8, 4.8))
    ax.plot(df["gt_x"], df["gt_y"], label="ground truth")
    ax.plot(df["est_x"], df["est_y"], label="estimate")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Trajectory")
    ax.axis("equal")
    ax.legend(loc="best")
    fig.tight_layout()
    return _save(fig, output_dir, "trajectory", dpi)


def plot_uncertainty_calibration(df: pd.DataFrame, output_dir: Path, *, dpi: int = 300) -> list[Path]:
    _require_columns(df, ["cov_xx", "cov_yy"])
    error = _position_error(df)
    predicted_sigma = np.sqrt(np.maximum(df["cov_xx"].to_numpy(dtype=float) + df["cov_yy"].to_numpy(dtype=float), 0.0))

    order = np.argsort(predicted_sigma)
    bins = np.array_split(order, min(10, max(1, len(order))))
    pred = []
    obs = []
    for bin_idx in bins:
        if len(bin_idx) == 0:
            continue
        pred.append(float(np.mean(predicted_sigma[bin_idx])))
        obs.append(float(np.mean(error[bin_idx])))

    fig, ax = plt.subplots(figsize=(4.8, 4.0))
    ax.plot(pred, obs, marker="o", label="observed")
    max_axis = max(pred + obs + [1e-6])
    ax.plot([0.0, max_axis], [0.0, max_axis], linestyle="--", label="ideal")
    ax.set_xlabel("predicted position σ [m]")
    ax.set_ylabel("observed mean error [m]")
    ax.set_title("Uncertainty calibration")
    ax.legend(loc="best")
    fig.tight_layout()
    return _save(fig, output_dir, "calibration_curve", dpi)


def generate_figures(csv_path: Path, output_dir: Path, *, dpi: int = 300) -> list[Path]:
    df = pd.read_csv(csv_path)
    _require_columns(df, REQUIRED_COLUMNS)

    written: list[Path] = []
    written.extend(plot_trajectory(df, output_dir, dpi=dpi))

    if "visual_reliability" in df.columns:
        written.extend(plot_reliability_vs_error(df, output_dir, dpi=dpi))
    if "measurement_inflation" in df.columns:
        written.extend(plot_measurement_inflation(df, output_dir, dpi=dpi))
    if {"cov_xx", "cov_yy"}.issubset(df.columns):
        written.extend(plot_uncertainty_calibration(df, output_dir, dpi=dpi))

    return written


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate reliability diagnostic figures from an AEGIS-VIO CSV.")
    parser.add_argument("--csv", required=True, type=Path, help="Trajectory/evaluation CSV path.")
    parser.add_argument("--output_dir", required=True, type=Path, help="Directory for PNG/PDF figures.")
    parser.add_argument("--dpi", type=int, default=300, help="PNG export resolution.")
    args = parser.parse_args()

    written = generate_figures(args.csv, args.output_dir, dpi=args.dpi)
    print("wrote figures:")
    for path in written:
        print(f"  {path}")


if __name__ == "__main__":
    main()
