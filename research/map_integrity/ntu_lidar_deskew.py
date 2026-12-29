"""Paired KISS-ICP motion compensation ablation on actual NTU VIRAL eee_03."""
import argparse
import csv
import json
import subprocess
from importlib.metadata import version
from pathlib import Path

import numpy as np

from research.map_integrity import ntu_viral_audit as audit
from research.map_integrity import ntu_viral_calibration as calibration
from research.map_integrity.ntu_lidar_timing import point_fields
from research.map_integrity.ntu_viral_odometry import (
    LIDAR,
    REFERENCE,
    body_pose,
    evaluate,
    load_cal,
    transform,
)


def points_and_times(msg):
    a = point_fields(msg)
    p = np.column_stack([a[k].ravel() for k in ("x", "y", "z")]).astype(np.float64)
    t = a["t"].ravel().astype(np.float64)
    valid = np.isfinite(p).all(axis=1) & (np.linalg.norm(p, axis=1) > 0.)
    p, t = p[valid], t[valid]
    if len(p) < 100 or np.ptp(t) <= 0:
        raise ValueError("Insufficient valid points or degenerate time span")
    return np.ascontiguousarray(p), np.ascontiguousarray(t)


def replay(bag, cal_dir):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    engines, ext, names = {}, {}, {}
    for topic, label, file in zip(LIDAR, ("horizontal", "vertical"),
                                  ("lidar_horz.yaml", "lidar_vert.yaml")):
        c = load_cal(cal_dir/file)
        if c["pointcloud_topic"] != topic:
            raise ValueError("LiDAR topic mismatch")
        ext[topic] = transform(c["T_Body_Lidar"])
        names[topic] = []
        for deskew in (False, True):
            name = label + ("_deskew" if deskew else "_raw")
            cfg = KISSConfig()
            cfg.data.deskew = deskew
            cfg.data.min_range = 2.
            cfg.data.max_range = 80.
            cfg.mapping.voxel_size = .8
            # One thread for both conditions; this is a new paired rerun,
            # not reuse of the earlier potentially multithreaded baseline.
            cfg.registration.max_num_threads = 1
            engines[name] = KissICP(config=cfg)
            names[topic].append(name)
    lever = transform(load_cal(cal_dir/"leica_prism.yaml")["T_Body_Prism"])[:3, 3]
    rows = {name: [] for name in engines}
    ref, initial, last = [], {}, {}
    store = get_typestore(Stores.ROS1_NOETIC)
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in (*LIDAR, REFERENCE)]
        if {c.topic for c in connections} != {*LIDAR, REFERENCE}:
            raise ValueError("Missing LiDAR or evaluation reference")
        for c, _, raw in reader.messages(connections=connections):
            if c.msgtype != audit.TOPICS[c.topic]:
                raise ValueError("Unexpected ROS message type")
            msg = store.deserialize_ros1(raw, c.msgtype)
            t = audit.stamp_ns(msg)
            if c.topic in last and t <= last[c.topic]:
                raise ValueError("Nonmonotonic sensor timestamps")
            last[c.topic] = t
            if c.topic == REFERENCE:
                p = msg.pose.position
                ref.append((t, [p.x, p.y, p.z]))
                continue
            points, stamps = points_and_times(msg)
            for name in names[c.topic]:
                engine = engines[name]
                # Upstream 1.2.3 normalizes min/max internally. Pass actual
                # valid-point times, not an assumed uniform scan time.
                engine.register_frame(points, stamps if name.endswith("_deskew")
                                      else np.empty(0, dtype=np.float64))
                pose = transform(np.asarray(engine.last_pose)).copy()
                if name not in initial:
                    initial[name] = pose
                rows[name].append((t, body_pose(pose, initial[name], ext[c.topic]), True, 0))
    if [len(rows[n]) for n in ("horizontal_raw", "horizontal_deskew",
                               "vertical_raw", "vertical_deskew")] != [1814, 1814, 1813, 1813]:
        raise ValueError("Unexpected scan counts")
    return rows, ref, lever


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", required=True, type=Path)
    p.add_argument("--work", required=True, type=Path)
    p.add_argument("--output", required=True, type=Path)
    a = p.parse_args()
    digest = audit.sha256(a.archive)
    if digest != audit.ARCHIVE_SHA256:
        raise ValueError("Archive differs from audited source")
    a.work.mkdir(parents=True, exist_ok=True)
    cal_dir = a.work/"calibration"
    cal = calibration.extract(a.archive, cal_dir)
    bag = a.work/"eee_03.bag"
    audit.extract_bag(a.archive, bag)
    bag_hash = audit.sha256(bag)
    if bag_hash != "1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8":
        raise ValueError("Bag differs from audited source")
    rows, ref, lever = replay(bag, cal_dir)
    result = {"scope": "real_ntu_viral_native_kiss_icp_deskew_development_ablation",
              "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
              "archive_sha256": digest, "bag_sha256": bag_hash,
              "calibration_sha256": {k: v["sha256"] for k, v in cal.items()},
              "kiss_icp_version": version("kiss-icp"), "rosbags_version": version("rosbags"),
              "registration_threads": 1, "imu_used": False,
              "header_time_correction": False, "point_times": "raw valid-point uint32 values; upstream min/max normalization",
              "pose_rows": {k: len(v) for k, v in rows.items()},
              "reference_evaluation": evaluate(rows, ref, lever)}
    a.output.mkdir(parents=True, exist_ok=True)
    for name, trajectory in rows.items():
        with (a.output/(name+".csv")).open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["timestamp_ns", "updated", "inliers"]+
                            [f"T{i}{j}" for i in range(4) for j in range(4)])
            for t, pose, updated, inliers in trajectory:
                writer.writerow([t, int(updated), inliers, *pose.ravel()])
    with (a.output/"leica_reference.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["timestamp_ns", "x", "y", "z"])
        for t, pos in ref:
            writer.writerow([t, *pos])
    (a.output/"report.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
