"""Replay the EuRoC left-camera front-end with integer time association.

Exports image quality and feature matching diagnostics, not trajectory or VIO.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.audit_euroc import audit_sequence, read_stream
from src.feature_tracker import ORBFeatureTracker
from src.reliability import visual_reliability


def replay(sequence: Path, max_pairs: int | None = None):
    audit = audit_sequence(sequence)
    root = sequence / "mav0"
    camera_t, records = read_stream(root, "cam0", 2)
    imu_t, _ = read_stream(root, "imu0", 7)
    if max_pairs is not None and max_pairs < 1:
        raise ValueError("max_pairs must be positive")
    tracker = ORBFeatureTracker()
    cv2.setRNGSeed(7)
    cv2.setNumThreads(1)
    output = []
    previous_image = None
    previous_time = None
    for t, (_, filename) in zip(camera_t, records):
        if not audit["overlap_start_ns"] <= t <= audit["overlap_end_ns"]:
            continue
        if max_pairs is not None and len(output) >= max_pairs:
            break
        image = cv2.imread(str(root / "cam0" / "data" / filename), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"Unable to decode {filename}")
        if previous_image is not None:
            match = tracker.match(previous_image, image)
            quality = match.visual_quality()
            start = np.searchsorted(imu_t, previous_time, side="right")
            end = np.searchsorted(imu_t, t, side="right")
            # Latest available IMU sample: no future sample is associated.
            latest = end - 1
            if latest < 0:
                raise ValueError("Missing prior IMU sample")
            output.append({
                "timestamp_ns": int(t),
                "time_s": float((t - camera_t[0]) * 1e-9),
                "image_dt_s": float((t - previous_time) * 1e-9),
                "imu_packets_since_previous_frame": int(end - start),
                "latest_imu_age_s": float((t - imu_t[latest]) * 1e-9),
                "keypoints": len(match.keypoints_2),
                "matches": len(match.matches),
                "inlier_ratio": match.inlier_ratio,
                "blur_score": quality.blur_score,
                "brightness": quality.brightness,
                "spatial_spread": quality.spatial_spread,
                "reliability_score": visual_reliability(quality),
            })
        previous_image, previous_time = image, t
    if not output:
        raise ValueError("No camera pairs in the common interval")
    return output, audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--max-pairs", type=int)
    args = parser.parse_args()
    rows, audit = replay(args.sequence, args.max_pairs)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    with (args.output_dir / "frontend.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    report = {"evidence": "real_image_frontend_diagnostics_only", "audit": audit,
              "processed_pairs": len(rows), "max_pairs": args.max_pairs,
              "opencv": cv2.__version__, "rng_seed": 7,
              "mean_inlier_ratio": float(np.mean([r["inlier_ratio"] for r in rows])),
              "mean_reliability": float(np.mean([r["reliability_score"] for r in rows]))}
    text = json.dumps(report, indent=2, allow_nan=False)
    (args.output_dir / "frontend_manifest.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
