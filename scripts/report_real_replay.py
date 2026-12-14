"""Generate research plots and a failure-onset audit from a real EuRoC replay."""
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

from aegis_vio.evaluation.failure_onset import binary_scores, future_onset_labels


def evaluate(directory, output, horizon, threshold, cutoff):
    manifest = json.loads((directory / "manifest.json").read_text())
    if manifest["evidence"] != "real_euroc_stereo_imu_development_replay":
        raise ValueError("Expected real EuRoC replay evidence, not synthetic proxies")
    output.mkdir(parents=True, exist_ok=True)
    records = {}
    frames = {}
    for method in ("fixed", "adaptive"):
        df = pd.read_csv(directory / f"{method}.csv")
        gt = df[["gt_x", "gt_y", "gt_z"]].to_numpy(float)
        est = df[["est_x", "est_y", "est_z"]].to_numpy(float)
        errors = np.linalg.norm(est - gt, axis=1)
        times = df["time_s"].to_numpy(float)
        labels = future_onset_labels(times, errors, horizon, threshold)
        score = df["risk"].to_numpy(float)
        records[method] = {"risk": binary_scores(labels, score, cutoff),
                           "visual_degradation": binary_scores(labels, 1-df["quality"].to_numpy(float), cutoff)}
        df["position_error_m"], df["future_onset_label"] = errors, labels
        df.to_csv(output / f"{method}_labels.csv", index=False)
        frames[method] = df
    if not np.array_equal(frames["fixed"]["timestamp_ns"], frames["adaptive"]["timestamp_ns"]):
        raise ValueError("Paired replay timestamps differ")

    fig, ax = plt.subplots(figsize=(8, 6), layout="constrained")
    ref = frames["fixed"]
    ax.plot(ref.gt_x, ref.gt_y, label="Ground truth", linewidth=2)
    for method, df in frames.items():
        ax.plot(df.est_x, df.est_y, label=method)
    ax.set(xlabel="World x (m)", ylabel="World y (m)", title="EuRoC development replay (unaligned XY)")
    ax.axis("equal")
    ax.legend()
    fig.savefig(output / "trajectory_xy.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, layout="constrained")
    for method, df in frames.items():
        axes[0].plot(df.time_s, df.position_error_m, label=method)
        axes[1].plot(df.time_s, df.risk, label=method)
        axes[2].plot(df.time_s, df.position_nees_3d, label=method)
    axes[0].axhline(threshold, linestyle="--", label="onset threshold")
    axes[1].axhline(cutoff, linestyle="--", label="risk cutoff")
    axes[2].axhline(3., linestyle="--", label="ideal expected mean (3D)")
    axes[0].set_ylabel("Position error (m)")
    axes[1].set_ylabel("Risk score")
    axes[2].set_ylabel("Position NEES")
    axes[2].set_xlabel("Time (s)")
    for ax in axes:
        ax.legend()
    fig.savefig(output / "error_risk_consistency.png", dpi=180)
    plt.close(fig)

    report = {"evidence": "real_euroc_development_diagnostic_audit",
              "sequence": manifest["audit"]["sequence"], "source_revision": manifest["revision"],
              "horizon_s": horizon, "threshold_m": threshold, "cutoff": cutoff,
              "metrics": records,
              "limitations": "One development sequence; temporally correlated samples; no trained/calibrated predictor; no held-out claim."}
    (output / "failure_onset_report.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(json.dumps(report, indent=2, allow_nan=False), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--replay", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--horizon", type=float, default=1.)
    p.add_argument("--threshold", type=float, default=.25)
    p.add_argument("--cutoff", type=float, default=.75)
    a = p.parse_args()
    evaluate(a.replay, a.output, a.horizon, a.threshold, a.cutoff)


if __name__ == "__main__":
    main()
