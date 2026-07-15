"""Evaluate AEGIS-VIO trajectory CSV outputs.

Required CSV columns:
    est_x, est_y, est_z, gt_x, gt_y, gt_z

Optional columns:
    num_tracked_features
    visual_reliability, measurement_inflation
    err_x, err_y, err_z, cov_xx, cov_xy, cov_xz, cov_yx, cov_yy, cov_yz, cov_zx, cov_zy, cov_zz

Example:
    python scripts/evaluate_results.py --csv results/euroc_mh01.csv --sequence EuRoC_MH_01 --method AEGIS-VIO --align --output results/metrics.json
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
if str(REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(REPOSITORY_ROOT))

from src.evaluator import (
    ate_position_rmse,
    normalized_estimation_error_squared,
    position_errors,
    rpe_translation_rmse,
    tracking_failure_rate,
)

POSITION_COLUMNS = ["est_x", "est_y", "est_z", "gt_x", "gt_y", "gt_z"]
COVARIANCE_COLUMNS = [
    "cov_xx",
    "cov_xy",
    "cov_xz",
    "cov_yx",
    "cov_yy",
    "cov_yz",
    "cov_zx",
    "cov_zy",
    "cov_zz",
]
ERROR_COLUMNS = ["err_x", "err_y", "err_z"]


def _require_columns(df: pd.DataFrame, columns: list[str]) -> None:
    missing = [column for column in columns if column not in df.columns]
    if missing:
        raise ValueError(f"missing required CSV columns: {', '.join(missing)}")


def _has_columns(df: pd.DataFrame, columns: list[str]) -> bool:
    return all(column in df.columns for column in columns)


def _covariances_from_columns(df: pd.DataFrame):
    values = df[COVARIANCE_COLUMNS].to_numpy(dtype=float)
    return values.reshape((-1, 3, 3))


def _safe_correlation(x: np.ndarray, y: np.ndarray) -> float:
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    if x.size != y.size or x.size < 2:
        return float("nan")
    if np.std(x) <= 1e-12 or np.std(y) <= 1e-12:
        return float("nan")
    return float(np.corrcoef(x, y)[0, 1])


def evaluate_dataframe(
    df: pd.DataFrame,
    *,
    sequence: str,
    method: str,
    align: bool,
    with_scale: bool,
    rpe_delta: int,
    minimum_features: int,
) -> dict[str, Any]:
    """Evaluate one trajectory dataframe and return paper-table-ready metrics."""

    _require_columns(df, POSITION_COLUMNS)
    estimated = df[["est_x", "est_y", "est_z"]].to_numpy(dtype=float)
    ground_truth = df[["gt_x", "gt_y", "gt_z"]].to_numpy(dtype=float)
    errors_m = position_errors(estimated, ground_truth)

    metrics: dict[str, Any] = {
        "sequence": sequence,
        "method": method,
        "num_poses": int(len(df)),
        "alignment": "sim3" if align and with_scale else "se3" if align else "none",
        "ate_rmse_m": ate_position_rmse(estimated, ground_truth, align=align, with_scale=with_scale),
        "rpe_trans_rmse_m": rpe_translation_rmse(estimated, ground_truth, delta=rpe_delta),
        "rpe_delta_frames": int(rpe_delta),
    }

    if "num_tracked_features" in df.columns:
        metrics["tracking_failure_rate"] = tracking_failure_rate(
            df["num_tracked_features"].to_numpy(dtype=float),
            minimum_features=minimum_features,
        )
        metrics["mean_tracked_features"] = float(df["num_tracked_features"].mean())
        metrics["min_tracked_features"] = int(df["num_tracked_features"].min())

    if "visual_reliability" in df.columns:
        reliability = df["visual_reliability"].to_numpy(dtype=float)
        metrics["mean_visual_reliability"] = float(np.mean(reliability))
        metrics["min_visual_reliability"] = float(np.min(reliability))
        metrics["reliability_error_corr"] = _safe_correlation(reliability, errors_m)
        metrics["one_minus_reliability_error_corr"] = _safe_correlation(1.0 - reliability, errors_m)

    if "measurement_inflation" in df.columns:
        inflation = df["measurement_inflation"].to_numpy(dtype=float)
        metrics["mean_measurement_inflation"] = float(np.mean(inflation))
        metrics["max_measurement_inflation"] = float(np.max(inflation))
        metrics["inflation_error_corr"] = _safe_correlation(inflation, errors_m)

    if _has_columns(df, ERROR_COLUMNS + COVARIANCE_COLUMNS):
        errors = df[ERROR_COLUMNS].to_numpy(dtype=float)
        covariances = _covariances_from_columns(df)
        nees = normalized_estimation_error_squared(errors, covariances)
        metrics["nees_mean"] = float(nees.mean())
        metrics["nees_median"] = float(pd.Series(nees).median())
        metrics["nees_p95"] = float(pd.Series(nees).quantile(0.95))

    return metrics


def _write_metrics(metrics: dict[str, Any], output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if output_path.suffix.lower() == ".json":
        output_path.write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        return
    if output_path.suffix.lower() == ".csv":
        pd.DataFrame([metrics]).to_csv(output_path, index=False)
        return
    raise ValueError("--output must end in .json or .csv")


def _print_metrics(metrics: dict[str, Any]) -> None:
    print("AEGIS-VIO evaluation")
    print("--------------------")
    for key, value in metrics.items():
        if isinstance(value, float):
            print(f"{key}: {value:.6f}")
        else:
            print(f"{key}: {value}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate AEGIS-VIO trajectory CSV outputs.")
    parser.add_argument("--csv", required=True, help="CSV file with estimated and ground-truth trajectory columns.")
    parser.add_argument("--sequence", default="unknown", help="Dataset sequence name for reporting tables.")
    parser.add_argument("--method", default="AEGIS-VIO", help="Method name for reporting tables.")
    parser.add_argument("--align", action="store_true", help="Align estimate to ground truth before ATE reporting.")
    parser.add_argument(
        "--no-scale",
        action="store_true",
        help="Use SE(3)-only alignment instead of Sim(3) when --align is enabled.",
    )
    parser.add_argument("--rpe-delta", type=int, default=1, help="Frame interval for translational RPE.")
    parser.add_argument(
        "--minimum-features",
        type=int,
        default=30,
        help="Minimum tracked feature count before a frame is counted as tracking failure.",
    )
    parser.add_argument("--output", help="Optional .json or .csv metrics output path.")
    args = parser.parse_args()

    df = pd.read_csv(args.csv)
    metrics = evaluate_dataframe(
        df,
        sequence=args.sequence,
        method=args.method,
        align=args.align,
        with_scale=not args.no_scale,
        rpe_delta=args.rpe_delta,
        minimum_features=args.minimum_features,
    )

    _print_metrics(metrics)
    if args.output:
        _write_metrics(metrics, Path(args.output))


if __name__ == "__main__":
    main()
