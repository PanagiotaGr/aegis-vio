"""Evaluate genuine EuRoC replay CSVs, not generated trajectories."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from aegis_vio.evaluation.sequence_calibration import fit_and_evaluate

CAL = ("V1_01_easy", "V1_02_medium")
EVAL = ("MH_01_easy", "MH_04_difficult")
METHODS = ("fixed", "adaptive", "pixel_fixed", "pixel_adaptive")


def load(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    valid = [r for r in rows if r["gt_x"] and r["position_nees_3d"]]
    if not valid:
        raise ValueError(f"No reference associations: {path}")
    ts = np.array([int(r["timestamp_ns"]) for r in valid], dtype=np.int64)
    if np.any(np.diff(ts) <= 0):
        raise ValueError(f"Nonmonotonic timestamps: {path}")
    e = np.array([[float(r["est_"+a])-float(r["gt_"+a]) for a in "xyz"] for r in valid])
    n = np.array([float(r["position_nees_3d"]) for r in valid])
    risk = np.array([float(r["risk"]) for r in valid])
    if not np.isfinite(e).all() or not np.isfinite(n).all() or not np.isfinite(risk).all():
        raise ValueError(f"Nonfinite evaluation data: {path}")
    return n, np.linalg.norm(e, axis=1), risk, len(rows)


def risk_curve(errors, risk):
    out = []
    for threshold in (0., .1, .2, .3, .4, .5, .6, .7, .8, .9, 1.):
        keep = risk <= threshold
        out.append({
            "threshold": threshold, "retained": int(keep.sum()),
            "coverage": float(keep.mean()),
            "retained_ate_rmse_m": float(np.sqrt(np.mean(errors[keep]**2))) if keep.any() else None,
            "retained_error_over_1m_fraction": float(np.mean(errors[keep] > 1.)) if keep.any() else None,
        })
    return out


def evaluate(root):
    provenance = {}
    for seq in CAL + EVAL:
        manifest = json.loads((root / seq / "manifest.json").read_text())
        acquisition = json.loads((root / seq / "acquisition.json").read_text())
        if manifest.get("evidence") != "real_euroc_stereo_imu_development_replay":
            raise ValueError(f"Unexpected replay evidence: {seq}")
        if acquisition.get("sequence") != seq or not acquisition.get("archive_sha256"):
            raise ValueError(f"Unexpected acquisition: {seq}")
        provenance[seq] = {"replay": manifest, "acquisition": acquisition}
    revisions = {x["replay"]["revision"] for x in provenance.values()}
    if len(revisions) != 1:
        raise ValueError("Mixed source revisions")
    report = {"scope": "recorded_real_euroc_stereo_imu_pose_only",
              "calibration": list(CAL), "evaluation": list(EVAL),
              "provenance": provenance, "methods": {}}
    for method in METHODS:
        records = {s: load(root / s / f"{method}.csv") for s in CAL + EVAL}
        calibration = {s: records[s][0] for s in CAL}
        evaluation = {s: records[s][0] for s in EVAL}
        report["methods"][method] = {
            "position_covariance": fit_and_evaluate(calibration, evaluation),
            "heldout_risk_coverage": {s: risk_curve(records[s][1], records[s][2]) for s in EVAL},
            "sample_counts": {s: {"associated": len(v[0]), "total": v[3]} for s, v in records.items()},
        }
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(evaluate(args.root), indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
