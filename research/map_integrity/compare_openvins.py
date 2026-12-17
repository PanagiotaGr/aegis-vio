"""Compare externally executed OpenVINS and AEGIS on identical reference associations.

Input OpenVINS TUM export: seconds tx ty tz qx qy qz qw, IMU/body frame.
This does not execute OpenVINS or establish identical initialization.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def rigid_align(est, gt):
    a, b = est-est.mean(0), gt-gt.mean(0)
    u, _, vt = np.linalg.svd(a.T @ b)
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u @ vt)
    return a @ (u @ d @ vt) + gt.mean(0)


def compare(aegis_csv, openvins_tum, tolerance_s=.01):
    with aegis_csv.open(newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["gt_x"]]
    ext = np.loadtxt(openvins_tum, ndmin=2)
    if ext.shape[1] != 8 or not np.isfinite(ext).all() or len(ext) < 3:
        raise ValueError("Expected finite TUM trajectory with eight columns")
    if np.any(np.diff(ext[:, 0]) <= 0):
        raise ValueError("OpenVINS timestamps must be strictly increasing")
    if tolerance_s <= 0:
        raise ValueError("Positive time tolerance required")
    times = ext[:, 0]
    matches, used = [], set()
    for row in rows:
        t = int(row["timestamp_ns"]) * 1e-9
        j = int(np.searchsorted(times, t))
        candidates = [i for i in (j-1, j) if 0 <= i < len(times)]
        if not candidates:
            continue
        i = min(candidates, key=lambda x: abs(times[x]-t))
        if i in used or abs(times[i]-t) > tolerance_s:
            continue
        used.add(i)
        matches.append((row, ext[i, 1:4], abs(times[i]-t)))
    if len(matches) < 3:
        raise ValueError("Insufficient common timestamp matches")
    gt = np.array([[float(r["gt_"+x]) for x in "xyz"] for r, _, _ in matches])
    a = np.array([[float(r["est_"+x]) for x in "xyz"] for r, _, _ in matches])
    b = np.array([v for _, v, _ in matches])
    if not np.isfinite(gt).all() or not np.isfinite(a).all():
        raise ValueError("Nonfinite AEGIS/reference position")
    out = {"scope": "retrospective_common_timestamp_SE3_aligned_position_comparison",
           "associated": len(matches), "aegis_reference_rows": len(rows),
           "openvins_rows": len(ext), "max_time_offset_s": max(dt for _, _, dt in matches),
           "methods": {}}
    for name, pos in (("aegis", a), ("openvins", b)):
        aligned = rigid_align(pos, gt)
        out["methods"][name] = {
            "ate_rmse_m_se3_aligned": float(np.sqrt(np.mean(np.sum((aligned-gt)**2, axis=1)))),
            "translation_increment_rmse_m_se3_aligned": float(np.sqrt(np.mean(
                np.sum((np.diff(aligned, axis=0)-np.diff(gt, axis=0))**2, axis=1)))),
        }
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--aegis", type=Path, required=True)
    p.add_argument("--openvins", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(compare(args.aegis, args.openvins), indent=2)+"\n")


if __name__ == "__main__":
    main()
