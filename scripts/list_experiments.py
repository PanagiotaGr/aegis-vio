"""Inspect AEGIS-VIO experiment manifests.

This small CLI makes the reproducibility manifest visible from the command line
without requiring users to manually read YAML files.

Examples:
    python scripts/list_experiments.py --manifest experiments/experiments.yaml
    python scripts/list_experiments.py --manifest experiments/experiments.yaml --format markdown
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import pandas as pd
import yaml


EXPERIMENT_COLUMNS = ["id", "dataset", "sequence", "method", "seed", "primary_metric"]


def load_manifest(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        manifest = yaml.safe_load(handle)
    if not isinstance(manifest, dict):
        raise ValueError("experiment manifest must be a YAML mapping")
    if "experiments" not in manifest:
        raise ValueError("experiment manifest must contain an 'experiments' list")
    return manifest


def experiments_to_dataframe(manifest: dict[str, Any]) -> pd.DataFrame:
    rows: list[dict[str, Any]] = []
    for experiment in manifest.get("experiments", []):
        reporting = experiment.get("reporting", {}) or {}
        rows.append(
            {
                "id": experiment.get("id"),
                "dataset": experiment.get("dataset"),
                "sequence": experiment.get("sequence"),
                "method": experiment.get("method"),
                "seed": experiment.get("seed"),
                "primary_metric": reporting.get("primary_metric"),
            }
        )
    return pd.DataFrame(rows, columns=EXPERIMENT_COLUMNS)


def format_experiments(df: pd.DataFrame, table_format: str) -> str:
    if table_format == "markdown":
        return df.to_markdown(index=False)
    if table_format == "csv":
        return df.to_csv(index=False).strip()
    if table_format == "text":
        return df.to_string(index=False)
    raise ValueError(f"unsupported format: {table_format}")


def main() -> None:
    parser = argparse.ArgumentParser(description="List experiments from an AEGIS-VIO reproducibility manifest.")
    parser.add_argument("--manifest", type=Path, default=Path("experiments/experiments.yaml"))
    parser.add_argument("--format", choices=["text", "markdown", "csv"], default="text")
    args = parser.parse_args()

    manifest = load_manifest(args.manifest)
    df = experiments_to_dataframe(manifest)
    print(format_experiments(df, args.format))


if __name__ == "__main__":
    main()
