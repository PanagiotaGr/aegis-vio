"""Evaluate planar navigation odometry against independent simulator reference.

Run on the original native ROS 2 MCAP artifact in a Jazzy environment.
The evaluator does not publish to any ROS topic.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from aegis_vio.evaluation.odometry_comparison import compare_odometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    with (args.run/"ground_truth.csv").open(newline="") as stream:
        pilot = [int(row["timestamp_ns"]) for row in csv.DictReader(stream)]
    if not pilot:
        raise ValueError("Missing pilot observation interval")
    topics = ("/ground_truth/odom", "/nav/odom", "/wheel/odom")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.run/"bag"), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    if set(types) != set(topics):
        raise ValueError("Missing required recorded odometry topics")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    rows = {topic: [] for topic in topics}
    yaws = {topic: {} for topic in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if not pilot[0] <= stamp <= pilot[-1]:
            continue
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        rows[topic].append((stamp, p.x, p.y, 0.))
        yaws[topic][stamp] = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    result = compare_odometry(*(rows[t] for t in topics))
    gt, nav = yaws[topics[0]], yaws[topics[1]]
    times = sorted(gt)
    gt_times = np.asarray(times, dtype=np.int64)
    yaw_errors = []
    for t, value in sorted(nav.items()):
        i = int(np.searchsorted(gt_times,t))
        if i < len(times) and times[i] == t:
            reference = gt[t]
        elif i == 0 or i == len(times) or times[i]-times[i-1] > 100_000_000:
            continue
        else:
            a,b = gt[times[i-1]],gt[times[i]]
            delta = math.atan2(math.sin(b-a),math.cos(b-a))
            reference = a+delta*(t-times[i-1])/(times[i]-times[i-1])
        yaw_errors.append(math.atan2(math.sin(value-reference),math.cos(value-reference)))
    result["nav_yaw_associations"] = len(yaw_errors)
    result["nav_yaw_rmse_deg"] = float(np.degrees(np.sqrt(np.mean(np.square(yaw_errors))))) if yaw_errors else None
    result["mission_observation_interval_ns"] = [pilot[0],pilot[-1]]
    result["evidence"] = "native_mcap_planar_navigation_odometry"
    result["note"] = "No fitted alignment; nav/odom excludes SLAM map-to-odom correction. Wheel is an offline comparator only."
    (args.run/"trajectory_report.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print(json.dumps(result, indent=2, allow_nan=False))
    if result["unique_estimator_samples"] < 10 or result["paired_associations"] < .95*result["unique_estimator_samples"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
