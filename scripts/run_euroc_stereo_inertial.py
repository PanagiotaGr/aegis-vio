"""Replay real EuRoC stereo + IMU through the shared loosely coupled estimator."""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from aegis_vio.core.state import VIOState, normalize_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise, rotation_matrix
from aegis_vio.estimation.stereo_inertial import StereoInertial
from aegis_vio.estimation.structureless_inertial import StructurelessInertial
from aegis_vio.evaluation.metrics import ate_rmse, rpe_rmse
from aegis_vio.frontend.stereo_vo import StereoVO
from aegis_vio.uncertainty.metrics import nees
from scripts.audit_euroc import audit_sequence, read_stream


def camera(root, sensor):
    cal = yaml.safe_load((root / sensor / "sensor.yaml").read_text())
    fx, fy, cx, cy = cal["intrinsics"]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], float)
    if cal["distortion_model"] not in ("radial-tangential", "radtan"):
        raise ValueError("EuRoC replay expects radial-tangential distortion")
    return K, np.array(cal["distortion_coefficients"], float), np.array(
        cal["T_BS"]["data"], float
    ).reshape(4, 4), tuple(cal["resolution"])


def gt_at(t, times, data):
    i = int(np.searchsorted(times, t, side="left"))
    if i < len(times) and times[i] == t:
        return data[i].copy()
    if i == 0 or i == len(times) or times[i] - times[i-1] > 50_000_000:
        return None
    alpha = (int(t) - int(times[i-1])) / (int(times[i]) - int(times[i-1]))
    a, b = data[i-1], data[i]
    out = (1-alpha) * a + alpha * b
    q0, q1 = a[3:7], b[3:7]
    if q0 @ q1 < 0:
        q1 = -q1
    out[3:7] = normalize_quaternion((1-alpha) * q0 + alpha * q1)
    return out


def replay(sequence, max_pairs=None, skip_pairs=0, include_structureless=False):
    audit = audit_sequence(sequence)
    root = sequence / "mav0"
    left_t, left_rows = read_stream(root, "cam0", 2)
    right_t, right_rows = read_stream(root, "cam1", 2)
    imu_t, imu_rows = read_stream(root, "imu0", 7)
    gt_t, gt_rows = read_stream(root, "state_groundtruth_estimate0", 17)
    gt_data = np.array([r[1:] for r in gt_rows], float)
    imu_data = np.array([r[1:] for r in imu_rows], float)
    left_names = {int(t): r[1] for t, r in zip(left_t, left_rows)}
    right_names = {int(t): r[1] for t, r in zip(right_t, right_rows)}
    pairs = sorted(set(left_names) & set(right_names))
    pairs = [t for t in pairs if audit["overlap_start_ns"] <= t <= audit["overlap_end_ns"]]
    if skip_pairs < 0 or (max_pairs is not None and max_pairs < 2):
        raise ValueError("Invalid pair limits")
    pairs = pairs[skip_pairs:]
    if max_pairs is not None:
        pairs = pairs[:max_pairs]
    if len(pairs) < 2:
        raise ValueError("Not enough common stereo frames")
    t0 = pairs[0]
    initial = gt_at(t0, gt_t, gt_data)
    if initial is None:
        raise ValueError("Missing initial GT pose and velocity")
    # Ground truth is used only for initial world pose/velocity and offline
    # evaluation, never as a correction or a source of IMU bias values.
    K0, D0, T0, size = camera(root, "cam0")
    K1, D1, T1, size1 = camera(root, "cam1")
    if size != size1:
        raise ValueError("Stereo resolution mismatch")
    cal = yaml.safe_load((root / "imu0/sensor.yaml").read_text())
    if not np.allclose(np.array(cal["T_BS"]["data"]).reshape(4, 4), np.eye(4), atol=1e-6):
        raise ValueError("This EuRoC path requires IMU/body frame identity")
    noise = IMUNoise(gyro=float(cal["gyroscope_noise_density"]),
                     accel=float(cal["accelerometer_noise_density"]),
                     gyro_bias=float(cal["gyroscope_random_walk"]),
                     accel_bias=float(cal["accelerometer_random_walk"]))
    T_w_b = np.eye(4)
    T_w_b[:3, :3] = rotation_matrix(normalize_quaternion(initial[3:7]))
    T_w_b[:3, 3] = initial[:3]
    engines = {}
    methods = ["fixed", "adaptive"]
    if include_structureless:
        methods.extend(["pixel_fixed", "pixel_adaptive"])
    for method in methods:
        state = VIOState(p_wb=initial[:3].copy(), q_wb=initial[3:7].copy(),
                         v_wb=initial[7:10].copy())
        vo = StereoVO(K0, D0, K1, D1, T0, T1, size, T_w_b)
        cls = StructurelessInertial if method.startswith("pixel_") else StereoInertial
        engines[method] = cls(vo, ErrorStateEKF(state, noise=noise),
                              adaptive=method.endswith("adaptive"))
    i = int(np.searchsorted(imu_t, t0, side="right")) - 1
    if i < 0:
        raise ValueError("Missing initial IMU measurement")
    for engine in engines.values():
        engine.push_imu(t0, imu_data[i, 3:6], imu_data[i, :3])
    i += 1
    cv2.setNumThreads(1)
    rows = {method: [] for method in engines}
    for t in pairs:
        while i < len(imu_t) and imu_t[i] <= t:
            for engine in engines.values():
                engine.push_imu(int(imu_t[i]), imu_data[i, 3:6], imu_data[i, :3])
            i += 1
        images = [cv2.imread(str(root / sensor / "data" / name), cv2.IMREAD_GRAYSCALE)
                  for sensor, name in (("cam0", left_names[t]), ("cam1", right_names[t]))]
        if any(image is None for image in images):
            raise ValueError(f"Cannot decode stereo pair {t}")
        truth = gt_at(t, gt_t, gt_data)
        for method, engine in engines.items():
            cv2.setRNGSeed(7)
            updated = engine.push_stereo(t, *images)
            if t == t0 and not method.startswith("pixel_") and engine.vo.anchor is None:
                raise ValueError("Initial frame has insufficient stereo geometry")
            state = engine.ekf.state
            dof = getattr(engine, "nis_dof", 3 if engine.nis is not None else 0)
            row = {"timestamp_ns": t, "time_s": (t-t0)*1e-9, "updated": updated,
                   "quality": engine.quality, "nis_3d": None if method.startswith("pixel_") else engine.nis,
                   "nis": engine.nis, "nis_dof": dof,
                   "nis_per_dof": engine.nis/dof if dof and engine.nis is not None else None,
                   "pixel_features": getattr(engine, "features", None), "risk": engine.risk()}
            for j, axis in enumerate("xyz"):
                row["est_" + axis] = float(state.p_wb[j])
                row["gt_" + axis] = None if truth is None else float(truth[j])
            row["position_nees_3d"] = None if truth is None else nees(
                state.p_wb - truth[:3], state.position_covariance
            )
            rows[method].append(row)
    report = {}
    for method, trajectory in rows.items():
        valid = [r for r in trajectory if r["gt_x"] is not None]
        if len(valid) < 2:
            raise ValueError("Insufficient independent GT associations")
        est = np.array([[r["est_" + a] for a in "xyz"] for r in valid])
        gt = np.array([[r["gt_" + a] for a in "xyz"] for r in valid])
        nis_values = [r["nis_3d"] for r in trajectory if r["nis_3d"] is not None]
        normalized = [r["nis_per_dof"] for r in trajectory if r["nis_per_dof"] is not None]
        report[method] = {"ate_rmse_m_unaligned": ate_rmse(est, gt),
                          "translation_increment_rmse_m": rpe_rmse(est, gt),
                          "ground_truth_path_length_m": float(np.linalg.norm(np.diff(gt, axis=0), axis=1).sum()),
                          "ground_truth_pairs": len(valid), "camera_pairs": len(trajectory),
                          "visual_updates": engines[method].visual_updates,
                          "visual_update_fraction": engines[method].visual_updates / len(trajectory),
                          "mean_position_nees_3d": float(np.mean([r["position_nees_3d"] for r in valid])),
                          "mean_nis_3d": float(np.mean(nis_values)) if nis_values else None,
                          "mean_nis_per_dof": float(np.mean(normalized)) if normalized else None}
    return rows, {"audit": audit, "metrics": report, "start_ns": pairs[0], "end_ns": pairs[-1]}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sequence", required=True, type=Path)
    p.add_argument("--output-dir", required=True, type=Path)
    p.add_argument("--max-pairs", type=int)
    p.add_argument("--skip-pairs", type=int, default=0)
    p.add_argument("--include-structureless", action="store_true")
    args = p.parse_args()
    rows, report = replay(args.sequence, args.max_pairs, args.skip_pairs, args.include_structureless)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for method, records in rows.items():
        with (args.output_dir / f"{method}.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
    report.update(evidence="real_euroc_stereo_imu_development_replay",
                  initialization="GT interpolated pose and velocity at first frame; zero biases",
                  revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                  opencv=cv2.__version__, numpy=np.__version__, max_pairs=args.max_pairs,
                  skip_pairs=args.skip_pairs, include_structureless=args.include_structureless)
    result = json.dumps(report, indent=2, allow_nan=False)
    (args.output_dir / "manifest.json").write_text(result + "\n")
    print(result, flush=True)
    if any(v["visual_updates"] == 0 for v in report["metrics"].values()):
        raise SystemExit("No successful visual corrections")


if __name__ == "__main__":
    main()
