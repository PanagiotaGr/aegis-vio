"""Evaluate empirical 3D position-covariance coverage across real EuRoC sequences."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from aegis_vio.evaluation.covariance_calibration import coverage_metrics, fit_inflation

SPLIT = {"V1_01_easy": "calibration", "V1_02_medium": "development",
         "V1_03_difficult": "held_out"}


def run(root, output):
    output.mkdir(parents=True, exist_ok=True)
    manifests = {}
    frames = {}
    for sequence in SPLIT:
        folder = root / sequence
        m = json.loads((folder / "manifest.json").read_text())
        acquisition = json.loads((folder / "acquisition.json").read_text())
        if (m["evidence"] != "real_euroc_stereo_imu_development_replay"
                or m["audit"]["sequence"] != sequence or acquisition["sequence"] != sequence
                or m["max_pairs"] is not None or m["skip_pairs"] != 100):
            raise ValueError(f"{sequence}: unexpected replay protocol")
        manifests[sequence] = {"replay": m, "acquisition": acquisition}
        frames[sequence] = {method: pd.read_csv(folder / f"{method}.csv")
                            for method in ("fixed", "adaptive")}
    if len({v["replay"]["revision"] for v in manifests.values()}) != 1:
        raise ValueError("Mixed estimator revisions")
    scales = {method: fit_inflation(frames["V1_01_easy"][method].position_nees_3d)
              for method in ("fixed", "adaptive")}
    rows = []
    summary = {}
    for sequence, role in SPLIT.items():
        summary[sequence] = {}
        for method, df in frames[sequence].items():
            values = df.position_nees_3d.to_numpy(float)
            raw = coverage_metrics(values)
            calibrated = coverage_metrics(values, scales[method])
            metrics = manifests[sequence]["replay"]["metrics"][method]
            summary[sequence][method] = {"raw": raw, "scaled": calibrated,
                                         "trajectory_metrics_unchanged": metrics}
            rows.append({"sequence": sequence, "role": role, "method": method,
                         "ate_rmse_m": metrics["ate_rmse_m_unaligned"],
                         "raw_nees": raw["mean_nees"], "scaled_nees": calibrated["mean_nees"],
                         "raw_95_coverage": raw["coverage"]["0.95"],
                         "scaled_95_coverage": calibrated["coverage"]["0.95"],
                         "inflation": scales[method]})
    pd.DataFrame(rows).to_csv(output / "benchmark.csv", index=False)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=True, layout="constrained")
    nominal = [.5, .9, .95, .99]
    for ax, method in zip(axes, ("fixed", "adaptive")):
        ax.plot(nominal, nominal, "--", label="Ideal")
        for sequence in SPLIT:
            entry = summary[sequence][method]
            for key, style in (("raw", ":"), ("scaled", "-")):
                ax.plot(nominal, [entry[key]["coverage"][str(p)] for p in nominal],
                        style, marker="o", label=f"{sequence} {key}")
        ax.set(title=method, xlabel="Nominal coverage", ylim=(-.03, 1.03))
        ax.legend(fontsize=6)
    axes[0].set_ylabel("Empirical coverage")
    fig.savefig(output / "coverage.png", dpi=180)
    plt.close(fig)
    result = {"evidence": "real_euroc_sequence_disjoint_covariance_audit",
              "split": SPLIT, "calibration_target": .95, "position_dof": 3,
              "scales": scales, "results": summary, "inputs": manifests,
              "limitations": "Post-hoc reported covariance only; no trajectory or filter change. Correlated samples; same-room held-out sequence, no generalization guarantee."}
    report = json.dumps(result, indent=2, allow_nan=False)
    (output / "manifest.json").write_text(report+"\n")
    print(report, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    run(a.root, a.output)


if __name__ == "__main__":
    main()
