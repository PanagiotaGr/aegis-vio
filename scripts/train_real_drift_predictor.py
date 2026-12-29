"""Train and evaluate a future displacement-drift model on real sequence splits."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from aegis_vio.evaluation.drift_predictor import (
    FEATURES,
    drift_labels,
    features,
    fit_logistic,
    predict,
    select_cutoff,
)
from aegis_vio.evaluation.failure_onset import binary_scores

SPLIT = {"train": "V1_02_medium", "calibration": "V1_01_easy", "test": "V1_03_difficult"}


def evaluate(root, output):
    output.mkdir(parents=True, exist_ok=True)
    data, inputs = {}, {}
    for role, name in SPLIT.items():
        folder = root / name
        m = json.loads((folder / "manifest.json").read_text())
        if (m["evidence"] != "real_euroc_stereo_imu_development_replay"
                or m["audit"]["sequence"] != name or m["max_pairs"] is not None
                or m["skip_pairs"] != 100):
            raise ValueError(f"Unexpected real-replay provenance: {name}")
        inputs[role] = {"sequence": name, "revision": m["revision"]}
        df = pd.read_csv(folder / "adaptive.csv")
        t = df.time_s.to_numpy(float)
        est = df[["est_x", "est_y", "est_z"]].to_numpy(float)
        gt = df[["gt_x", "gt_y", "gt_z"]].to_numpy(float)
        if not df.updated.isin([True, False]).all():
            raise ValueError("Invalid update flags")
        x = features(t, df.risk, df.quality, df.nis_3d, df.updated, est)
        y = drift_labels(t, est, gt)
        data[role] = (df, x, y)
    if len({v["revision"] for v in inputs.values()}) != 1:
        raise ValueError("Mixed estimator revisions")
    report = {"evidence": "real_euroc_future_relative_drift_prediction",
              "inputs": inputs, "horizon_s": 1., "threshold_m": .15,
              "feature_names": FEATURES, "history_s": .5, "max_calibration_fpr": .1,
              "class_counts": {role: {str(k): int(np.sum(y == k)) for k in (-1, 0, 1)}
                               for role, (_, _, y) in data.items()},
              "limitations": "One train, one calibration, one same-room test sequence; correlated frames. Scores not calibrated probabilities. No absolute-error or navigation safety claim."}
    _, x, y = data["train"]
    try:
        model = fit_logistic(x[y >= 0], y[y >= 0])
        _, x, y = data["calibration"]
        cutoff = select_cutoff(y[y >= 0], predict(model, x[y >= 0]))
    except ValueError as exc:
        report.update(status="insufficient_or_failed_fit", reason=str(exc))
    else:
        report.update(status="trained", cutoff=cutoff, metrics={})
        for role, (df, x, y) in data.items():
            score = predict(model, x)
            report["metrics"][role] = {
                "model": binary_scores(y, score, cutoff),
                "risk_baseline": binary_scores(y, df.risk, .75),
                "visual_degradation_baseline": binary_scores(y, 1-df.quality, .75),
            }
            valid = y >= 0
            report["metrics"][role]["brier_score"] = (
                float(np.mean((score[valid]-y[valid])**2)) if np.any(valid) else None)
            pd.DataFrame({"timestamp_ns": df.timestamp_ns, "time_s": df.time_s,
                          "relative_drift_label": y, "model_score": score,
                          "risk_baseline": df.risk}).to_csv(output / f"{role}_scores.csv", index=False)
        model.update(feature_names=FEATURES, cutoff=cutoff, inputs=inputs)
        (output / "model.json").write_text(json.dumps(model, indent=2, allow_nan=False)+"\n")
    result = json.dumps(report, indent=2, allow_nan=False)
    (output / "manifest.json").write_text(result+"\n")
    print(result, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    evaluate(a.root, a.output)


if __name__ == "__main__":
    main()
