"""Create paper-ready benchmark tables from AEGIS-VIO metric exports.

Inputs are one or more JSON/CSV files produced by ``scripts/evaluate_results.py``.
The script writes either Markdown, CSV, or LaTeX so the same benchmark results
can be reused in the README, a paper draft, and lab-review material.

Example:
    python scripts/make_benchmark_table.py \
      results/*/metrics.json \
      --format markdown \
      --output results/benchmark_table.md
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import pandas as pd

DEFAULT_COLUMNS = [
    "sequence",
    "method",
    "alignment",
    "ate_rmse_m",
    "rpe_trans_rmse_m",
    "nees_mean",
    "tracking_failure_rate",
    "mean_visual_reliability",
    "mean_measurement_inflation",
    "one_minus_reliability_error_corr",
]

DISPLAY_NAMES = {
    "sequence": "Sequence",
    "method": "Method",
    "alignment": "Align",
    "ate_rmse_m": "ATE RMSE ↓ [m]",
    "rpe_trans_rmse_m": "RPE trans. ↓ [m]",
    "nees_mean": "NEES ↓",
    "nis_mean": "NIS ↓",
    "tracking_failure_rate": "Fail rate ↓",
    "mean_tracked_features": "Mean tracks ↑",
    "mean_visual_reliability": "Mean ρ ↑",
    "min_visual_reliability": "Min ρ ↑",
    "mean_measurement_inflation": "Mean R infl. ↓",
    "max_measurement_inflation": "Max R infl. ↓",
    "reliability_error_corr": "Corr(ρ,error)",
    "one_minus_reliability_error_corr": "Corr(1-ρ,error) ↑",
    "inflation_error_corr": "Corr(R infl.,error) ↑",
    "fps": "FPS ↑",
}

LOWER_IS_BETTER = {
    "ate_rmse_m",
    "rpe_trans_rmse_m",
    "nees_mean",
    "nis_mean",
    "tracking_failure_rate",
    "mean_measurement_inflation",
    "max_measurement_inflation",
}

HIGHER_IS_BETTER = {
    "mean_tracked_features",
    "mean_visual_reliability",
    "min_visual_reliability",
    "one_minus_reliability_error_corr",
    "inflation_error_corr",
    "fps",
}


def _load_metrics(path: Path) -> list[dict[str, Any]]:
    if path.suffix.lower() == ".json":
        data = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(data, list):
            return data
        if isinstance(data, dict):
            return [data]
        raise ValueError(f"unsupported JSON root in {path}: expected object or list")

    if path.suffix.lower() == ".csv":
        return pd.read_csv(path).to_dict(orient="records")

    raise ValueError(f"unsupported metrics file extension: {path}")


def load_metric_files(paths: list[Path]) -> pd.DataFrame:
    rows: list[dict[str, Any]] = []
    for path in paths:
        rows.extend(_load_metrics(path))
    if not rows:
        raise ValueError("no metric rows were loaded")
    return pd.DataFrame(rows)


def _available_columns(df: pd.DataFrame, requested_columns: list[str]) -> list[str]:
    columns = [column for column in requested_columns if column in df.columns]
    missing = [column for column in requested_columns if column not in df.columns]
    if missing:
        print(f"warning: skipping missing columns: {', '.join(missing)}")
    return columns


def _sort_table(df: pd.DataFrame) -> pd.DataFrame:
    sort_columns = [column for column in ["sequence", "method"] if column in df.columns]
    if not sort_columns:
        return df
    return df.sort_values(sort_columns).reset_index(drop=True)


def _format_float(value: Any) -> str:
    if pd.isna(value):
        return "—"
    value = float(value)
    if abs(value) >= 100.0:
        return f"{value:.1f}"
    if abs(value) >= 10.0:
        return f"{value:.2f}"
    return f"{value:.4f}"


def format_table(df: pd.DataFrame, columns: list[str]) -> pd.DataFrame:
    table = df[columns].copy()
    for column in table.columns:
        if pd.api.types.is_numeric_dtype(table[column]):
            table[column] = table[column].map(_format_float)
    return table.rename(columns={column: DISPLAY_NAMES.get(column, column) for column in columns})


def best_by_sequence(df: pd.DataFrame, metric: str = "ate_rmse_m") -> pd.DataFrame:
    """Return the best row per sequence for a selected metric."""

    if "sequence" not in df.columns or metric not in df.columns:
        raise ValueError("best_by_sequence requires 'sequence' and selected metric columns")

    ascending = metric in LOWER_IS_BETTER or metric not in HIGHER_IS_BETTER
    idx = df.groupby("sequence")[metric].idxmin() if ascending else df.groupby("sequence")[metric].idxmax()
    return df.loc[idx].reset_index(drop=True)


def write_table(df: pd.DataFrame, output: Path, table_format: str) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    if table_format == "markdown":
        output.write_text(df.to_markdown(index=False) + "\n", encoding="utf-8")
    elif table_format == "csv":
        df.to_csv(output, index=False)
    elif table_format == "latex":
        output.write_text(df.to_latex(index=False, escape=False) + "\n", encoding="utf-8")
    else:
        raise ValueError(f"unsupported table format: {table_format}")


def build_table(
    metric_files: list[Path],
    *,
    columns: list[str] | None = None,
    best_only: bool = False,
    best_metric: str = "ate_rmse_m",
) -> pd.DataFrame:
    df = load_metric_files(metric_files)
    df = _sort_table(df)
    if best_only:
        df = best_by_sequence(df, metric=best_metric)
    selected_columns = _available_columns(df, columns or DEFAULT_COLUMNS)
    if not selected_columns:
        raise ValueError("none of the requested columns are available")
    return format_table(df, selected_columns)


def main() -> None:
    parser = argparse.ArgumentParser(description="Create benchmark tables from AEGIS-VIO metric exports.")
    parser.add_argument("metrics", nargs="+", type=Path, help="Metric .json/.csv files from evaluate_results.py")
    parser.add_argument("--output", required=True, type=Path, help="Output table path")
    parser.add_argument("--format", choices=["markdown", "csv", "latex"], default="markdown")
    parser.add_argument(
        "--columns",
        nargs="+",
        help="Optional metric columns to include. Defaults to the standard paper table columns.",
    )
    parser.add_argument("--best-only", action="store_true", help="Keep only the best method per sequence.")
    parser.add_argument("--best-metric", default="ate_rmse_m", help="Metric used when --best-only is enabled.")
    args = parser.parse_args()

    table = build_table(
        args.metrics,
        columns=args.columns,
        best_only=args.best_only,
        best_metric=args.best_metric,
    )
    write_table(table, args.output, args.format)
    print(f"wrote {len(table)} benchmark rows to {args.output}")


if __name__ == "__main__":
    main()
