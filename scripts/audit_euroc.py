"""Audit an extracted EuRoC ASL sequence before running an estimator."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml


def read_stream(root, sensor, expected_columns):
    path = root / sensor / "data.csv"
    with path.open(newline="") as f:
        rows = [r for r in csv.reader(f) if r and not r[0].lstrip().startswith("#")]
    if len(rows) < 2 or any(len(r) != expected_columns for r in rows):
        raise ValueError(f"{path}: expected at least two rows of {expected_columns} columns")
    times = np.array([int(r[0]) for r in rows], dtype=np.int64)
    if np.any(np.diff(times) <= 0):
        raise ValueError(f"{path}: timestamps must be strictly increasing")
    if expected_columns > 2 and not np.isfinite(np.array([r[1:] for r in rows], float)).all():
        raise ValueError(f"{path}: nonfinite sensor data")
    return times, rows


def stream_summary(t):
    dt = np.diff(t) * 1e-9
    return {"samples": len(t), "duration_s": float((t[-1] - t[0]) * 1e-9),
            "median_hz": float(1 / np.median(dt)), "max_gap_s": float(dt.max())}


def calibration(root, sensor):
    path = root / sensor / "sensor.yaml"
    data = yaml.safe_load(path.read_text())
    matrix = data["T_BS"]
    if (matrix["rows"], matrix["cols"]) != (4, 4):
        raise ValueError(f"{path}: expected 4x4 T_BS")
    T = np.array(matrix["data"], float).reshape(4, 4)
    R = T[:3, :3]
    if (not np.isfinite(T).all() or not np.allclose(T[3], [0, 0, 0, 1])
            or not np.allclose(R.T @ R, np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(R), 1, atol=1e-4)):
        raise ValueError(f"{path}: invalid rigid transform")
    if sensor.startswith("cam"):
        intrinsics = np.array(data["intrinsics"], float)
        if intrinsics.shape != (4,) or not np.isfinite(intrinsics).all() or min(intrinsics[:2]) <= 0:
            raise ValueError(f"{path}: invalid pinhole intrinsics")
        if data.get("camera_model") != "pinhole":
            raise ValueError(f"{path}: unsupported camera model")
    return T


def audit_sequence(sequence: Path) -> dict:
    root = sequence / "mav0"
    left, lrows = read_stream(root, "cam0", 2)
    right, rrows = read_stream(root, "cam1", 2)
    imu, _ = read_stream(root, "imu0", 7)
    gt, _ = read_stream(root, "state_groundtruth_estimate0", 17)
    transforms = {sensor: calibration(root, sensor) for sensor in ("cam0", "cam1", "imu0")}
    for sensor, rows in (("cam0", lrows), ("cam1", rrows)):
        for _, name in rows:
            if Path(name).name != name or not (root / sensor / "data" / name).is_file():
                raise ValueError(f"Missing or invalid image: {sensor}/{name}")
    paired = np.intersect1d(left, right, assume_unique=True)
    overlap_start = max(imu[0], gt[0], left[0], right[0])
    overlap_end = min(imu[-1], gt[-1], left[-1], right[-1])
    overlap = paired[(paired >= overlap_start) & (paired <= overlap_end)]
    if len(overlap) < 2:
        raise ValueError("Insufficient synchronized stereo/IMU/ground-truth overlap")
    baseline = np.linalg.norm(transforms["cam0"][:3, 3] - transforms["cam1"][:3, 3])
    if baseline <= 0:
        raise ValueError("Stereo baseline must be nonzero")
    return {
        "sequence": sequence.name, "evidence": "dataset_structure_audit_only",
        "streams": {k: stream_summary(v) for k, v in
                    (("cam0", left), ("cam1", right), ("imu0", imu), ("gt", gt))},
        "exact_stereo_pairs": len(paired), "pairs_in_common_overlap": len(overlap),
        "stereo_baseline_m": float(baseline),
        "overlap_start_ns": int(overlap_start), "overlap_end_ns": int(overlap_end),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    report = audit_sequence(args.sequence)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
