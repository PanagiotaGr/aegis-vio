"""Fit and evaluate a sequence-disjoint empirical risk calibration profile.

Example:
    python scripts/calibrate_risk.py \
        --calibration-csv results/euroc/calibration.csv \
        --evaluation-csv results/euroc/test.csv \
        --output results/euroc/risk_calibration.json

Both CSV files must contain a bounded ``risk`` score and a binary ``failure``
label. The evaluation file is never used while fitting the mapping.
"""
from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import pandas as pd

from aegis_vio.uncertainty.calibration import RiskCalibration, calibration_metrics


def run(calibration_csv: Path, evaluation_csv: Path, output: Path, *, score: str, label: str) -> dict:
    calibration = pd.read_csv(calibration_csv)
    evaluation = pd.read_csv(evaluation_csv)
    for frame, name in ((calibration, "calibration"), (evaluation, "evaluation")):
        missing = {score, label} - set(frame.columns)
        if missing:
            raise ValueError(f"{name} CSV is missing columns: {sorted(missing)}")
    profile = RiskCalibration.fit(calibration[score], calibration[label])
    raw = calibration_metrics(evaluation[score], evaluation[label])
    calibrated_scores = profile.predict(evaluation[score].to_numpy(float))
    calibrated = calibration_metrics(
        evaluation[score], evaluation[label], calibrated_scores
    )
    report = {
        "evidence": "sequence_disjoint_empirical_risk_calibration",
        "calibration_csv": str(calibration_csv),
        "evaluation_csv": str(evaluation_csv),
        "score_column": score,
        "label_column": label,
        "calibration_samples": len(calibration),
        "evaluation_samples": len(evaluation),
        "profile": asdict(profile),
        "raw_metrics": raw,
        "calibrated_metrics": calibrated,
        "limitations": (
            "Empirical calibration is valid only for the declared data split; "
            "it is not a calibrated collision probability or safety certificate."
        ),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration-csv", required=True, type=Path)
    parser.add_argument("--evaluation-csv", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--score", default="risk")
    parser.add_argument("--label", default="failure")
    args = parser.parse_args()
    print(json.dumps(run(args.calibration_csv, args.evaluation_csv, args.output,
                         score=args.score, label=args.label), indent=2))


if __name__ == "__main__":
    main()
