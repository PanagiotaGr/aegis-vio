"""Real KITTI cross-sensor baseline and delayed consistency experiment.

KISS-ICP is an external LiDAR-only estimator. Ground truth is evaluation-only.
The consistency check is not independent safety verification.
"""
import argparse
import json
import subprocess
from importlib.metadata import version
from pathlib import Path

import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP

from research.map_integrity.calibration import fit_scale, evaluate_scale
from research.map_integrity.kitti_acquire import DRIVES, acquire
from research.map_integrity.real_kitti import capture, transform, voxel_set


def lidar_poses(scans):
    cfg = KISSConfig()
    cfg.data.deskew = False  # no per-point timestamps in synchronized raw BIN
    cfg.mapping.voxel_size = 0.8
    cfg.data.max_range = 80.
    cfg.data.min_range = 2.
    engine = KissICP(config=cfg)
    poses = []
    for scan in scans:
        scan = np.ascontiguousarray(scan[np.isfinite(scan).all(axis=1)], dtype=np.float64)
        engine.register_frame(scan, np.empty(0, dtype=np.float64))
        pose = np.asarray(engine.last_pose).copy()
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("Invalid KISS-ICP pose")
        poses.append(pose)
    return poses


def discrepancy(scan, a, b):
    return float(np.max(np.linalg.norm(transform(scan, a)-transform(scan, b), axis=1)))


def prepare(records):
    scans = [r["raw_scan"] for r in records]
    forward = lidar_poses(scans)
    # Reverse estimates use five subsequent recorded scans, then are aligned
    # to the forward pose at the end of that window. This shares measurements
    # and anchor error; it is a delayed consistency proxy, not independent truth.
    for i, r in enumerate(records):
        r["lidar"] = forward[i]
        r["disagreement"] = discrepancy(r["scan"], r["pose"], forward[i])
        r["lidar_error"] = discrepancy(r["scan"], forward[i], r["truth_pose"])
        r["lidar_position_error"] = float(np.linalg.norm(
            forward[i][:3, 3]-r["truth_pose"][:3, 3]))
        if i+5 < len(records):
            backward = lidar_poses(scans[i:i+6][::-1])[-1]
            candidate = forward[i+5] @ backward
            r["delayed_pose"] = candidate
            r["cycle_error"] = discrepancy(r["scan"], forward[i], candidate)
        else:
            r["delayed_pose"] = None
            r["cycle_error"] = None
    return records


def metrics(pred, ref, admitted, recovered):
    common = len(pred & ref)
    return {"hit_iou": common/len(pred|ref), "hit_completeness": common/len(ref),
            "unmatched_hit_voxels": len(pred-ref), "missed_reference_hit_voxels": len(ref-pred),
            "admitted": admitted, "recovered": recovered}


def compare(records, scale, threshold):
    names = ("vo_all", "lidar_all", "vo_health", "cross_sensor_gate", "delayed_consistency")
    grids = {n: set() for n in names}
    counts = dict.fromkeys(names, 0)
    recovered = 0
    ref = set()
    for r in records:
        scan = r["scan"]
        ref |= voxel_set(r["reference"])
        accept = r["healthy"] and scale*max(r["disagreement"], .01) <= threshold
        for name, pose, keep in (
            ("vo_all", r["pose"], True), ("lidar_all", r["lidar"], True),
            ("vo_health", r["pose"], r["healthy"]),
            ("cross_sensor_gate", r["pose"], accept),
            ("delayed_consistency", r["pose"], accept),
        ):
            if keep:
                grids[name] |= voxel_set(transform(scan, pose))
                counts[name] += 1
        if not accept and r["delayed_pose"] is not None and r["cycle_error"] <= threshold:
            grids["delayed_consistency"] |= voxel_set(transform(scan, r["delayed_pose"]))
            counts["delayed_consistency"] += 1
            recovered += 1
    return {n: metrics(grids[n], ref, counts[n],
                       recovered if n == "delayed_consistency" else 0) for n in names}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--frames", type=int, default=60)
    p.add_argument("--local", action="store_true")
    args = p.parse_args()
    recordings, provenance = {}, {}
    for drive in DRIVES:
        provenance[drive] = acquire(drive, args.root, args.frames) if not args.local else {
            "source": "local KITTI prefix; provenance not independently verified"}
        recordings[drive] = prepare(capture(args.root, drive, args.frames, retain_geometry=True))
        print(f"Completed real VO/LiDAR comparison: {drive}", flush=True)
    # Fit an empirical disagreement-to-VO-endpoint-error score; no test fitting.
    arrays = {d: ([r["error"] for r in rs], [max(r["disagreement"], .01) for r in rs])
              for d, rs in recordings.items()}
    cal = {DRIVES[0]: arrays[DRIVES[0]]}
    test = {d: arrays[d] for d in DRIVES[1:]}
    scale = fit_scale(cal)
    report = {
        "scope": "real_kitti_stereo_vo_kiss_icp_delayed_consistency_development_pilot",
        "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        "kiss_icp_version": version("kiss-icp"), "deskew": False, "delay_frames": 5,
        "provenance": provenance, "frames_per_drive": args.frames,
        "calibration_drive": DRIVES[0], "evaluation_drives": list(DRIVES[1:]),
        "score_coverage": evaluate_scale(cal, test, scale), "heldout": {},
    }
    for drive in DRIVES[1:]:
        rs = recordings[drive]
        report["heldout"][drive] = {
            "vo_ate_rmse_m": float(np.sqrt(np.mean([r["position_error"]**2 for r in rs]))),
            "lidar_ate_rmse_m": float(np.sqrt(np.mean([r["lidar_position_error"]**2 for r in rs]))),
            "thresholds": {str(t): compare(rs, scale, t) for t in (.5, 1., 2., 5., 10.)},
            "diagnostics": [{k: r[k] for k in ("i", "healthy", "error", "lidar_error",
                                               "disagreement", "cycle_error")} for r in rs],
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(args.output, flush=True)


if __name__ == "__main__":
    main()
