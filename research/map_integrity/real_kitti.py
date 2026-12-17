"""Real KITTI stereo-VO and LiDAR endpoint map pilot (not full VIO or occupancy)."""
import argparse
import json
import subprocess
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import pykitti

from aegis_vio.frontend.stereo_vo import StereoVO
from research.map_integrity.calibration import fit_scale, evaluate_scale
from research.map_integrity.kitti_acquire import DATE, DRIVES, acquire


def transform(points, pose):
    return points @ pose[:3, :3].T + pose[:3, 3]


def capture(root, drive, frames, retain_geometry=False):
    data = pykitti.raw(str(root), DATE, drive)
    if len(data.oxts) != frames or len(data.timestamps) != frames:
        raise ValueError("Incomplete synchronized recording")
    t_body_cam0 = np.linalg.inv(data.calib.T_cam0_velo)
    t_body_cam1 = np.linalg.inv(data.calib.T_cam1_velo)
    t_imu_body = np.linalg.inv(data.calib.T_velo_imu)
    gt0 = data.oxts[0].T_w_imu @ t_imu_body
    left0 = np.array(data.get_cam0(0))
    vo = StereoVO(data.calib.K_cam0, np.zeros(5), data.calib.K_cam1, np.zeros(5),
                  t_body_cam0, t_body_cam1, left0.shape[::-1], np.eye(4))
    pose = np.eye(4)
    cv2.setNumThreads(1)
    records = []
    stale = 0
    for i in range(frames):
        cv2.setRNGSeed(7)
        estimate, diag = vo.update(np.array(data.get_cam0(i)), np.array(data.get_cam1(i)))
        if estimate is not None:
            pose = estimate
            stale = 0
        else:
            stale += 1
        healthy = estimate is not None and diag.get("inliers", 0) >= 15
        # A heuristic ranking proxy, NOT a pose covariance or calibrated probability.
        ratio = diag.get("inliers", 0) / max(1, diag.get("matches", 0))
        score = 0.05 + 0.015*i + 0.2*(1-ratio) + 0.15*stale
        truth = np.linalg.inv(gt0) @ data.oxts[i].T_w_imu @ t_imu_body
        raw_scan = np.asarray(data.get_velo(i), dtype=float)[:, :3]
        scan = raw_scan.copy()
        valid = np.isfinite(scan).all(axis=1)
        radius = np.linalg.norm(scan, axis=1)
        scan = scan[valid & (radius >= 2.) & (radius <= 25.)]
        if len(scan) < 100:
            raise ValueError("Insufficient real LiDAR returns")
        # Fixed subsampling independent of reference pose and estimator quality.
        scan = scan[::max(1, len(scan)//2000)][:2000]
        estimated = transform(scan, pose)
        reference = transform(scan, truth)
        error = float(np.linalg.norm(estimated-reference, axis=1).max())
        records.append({"i": i, "score": score, "error": error, "healthy": healthy,
                        "estimated": estimated, "reference": reference,
                        "position_error": float(np.linalg.norm(pose[:3, 3]-truth[:3, 3])),
                        "updated": estimate is not None})
        if retain_geometry:
            records[-1].update(scan=scan, raw_scan=raw_scan, pose=pose.copy(), truth_pose=truth)
    return records


def voxel_set(points, resolution=.5):
    return {tuple(k) for k in np.floor(points / resolution).astype(np.int64)}


def map_report(records, scale, threshold):
    names = ("always", "health", "spatial", "weighted")
    counts = dict.fromkeys(names, 0)
    grids = {k: defaultdict(float) for k in names}
    reference = set()
    for r in records:
        reference |= voxel_set(r["reference"])
        risk = scale * r["score"]
        voxels = voxel_set(r["estimated"])
        for name, accept in (("always", True), ("health", r["healthy"]),
                             ("spatial", r["healthy"] and risk <= threshold), ("weighted", True)):
            if accept:
                counts[name] += 1
                w = min(1., threshold/max(risk, 1e-12)) if name == "weighted" else 1.
                for cell in voxels:
                    grids[name][cell] += w
    out = {}
    for name in names:
        predicted = {k for k, v in grids[name].items() if v >= 1.}
        common = len(reference & predicted)
        out[name] = {"admitted_scans": counts[name], "reference_hit_voxels": len(reference),
                     "unmatched_predicted_hit_voxels": len(predicted-reference),
                     "missed_reference_hit_voxels": len(reference-predicted),
                     "hit_completeness": common/len(reference),
                     "hit_iou": common/len(reference|predicted)}
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--frames", type=int, default=60)
    parser.add_argument("--local", action="store_true",
                        help="Use existing legally acquired KITTI data prefix; no network.")
    args = parser.parse_args()
    results, provenance = {}, {}
    for drive in DRIVES:
        if not args.local:
            provenance[drive] = acquire(drive, args.root, args.frames)
        else:
            provenance[drive] = {"source": "user-supplied KITTI raw prefix; verify provenance"}
        results[drive] = capture(args.root, drive, args.frames)
        print(f"Finished real KITTI drive {drive}", flush=True)
    # First drive is calibration, other drives evaluation: not cross-city generalization.
    arrays = {d: ([r["error"] for r in rs], [r["score"] for r in rs]) for d, rs in results.items()}
    cal = {DRIVES[0]: arrays[DRIVES[0]]}
    test = {d: arrays[d] for d in DRIVES[1:]}
    scale = fit_scale(cal)
    report = {"scope": "real_kitti_raw_stereo_vo_lidar_endpoint_voxel_pilot",
              "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
              "calibration_drive": DRIVES[0], "evaluation_drives": list(DRIVES[1:]),
              "provenance": provenance, "frames_per_drive": args.frames,
              "scale_diagnostics": evaluate_scale(cal, test, scale), "heldout": {}}
    for drive in DRIVES[1:]:
        rs = results[drive]
        report["heldout"][drive] = {
            "ate_rmse_m": float(np.sqrt(np.mean([r["position_error"]**2 for r in rs]))),
            "visual_updates": sum(r["updated"] for r in rs),
            "threshold_sweep_m": {str(t): map_report(rs, scale, t) for t in (.5, 1., 2., 5., 10.)},
            "scan_diagnostics": [{k: v for k, v in r.items() if k not in ("estimated", "reference")}
                                 for r in rs],
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(args.output, flush=True)


if __name__ == "__main__":
    main()
