"""Observe an actual Gazebo/ROS execution and export fail-closed evidence."""
import argparse
import csv
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, Float64, UInt64


class Recorder(Node):
    def __init__(self):
        super().__init__("aegis_smoke")
        self.counts = dict(left=0, right=0, imu=0)
        self.risk, self.updates = 1., 0
        self.dropout = False
        self.moving_seen = self.halt_during_dropout = False
        self.dropout_rows = []
        self.gt, self.est, self.commands, self.risks = [], [], [], []
        self.pub = self.create_publisher(Twist, "/aegis/requested_cmd_vel", 10)
        for side in ("left", "right"):
            self.create_subscription(Image, f"/camera/{side}/image_raw",
                                     lambda _, key=side: self.count(key), qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", lambda _: self.count("imu"), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/ground_truth/odom",
                                 lambda m: self.pose(m, self.gt), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/aegis/odom", lambda m: self.pose(m, self.est), 10)
        self.create_subscription(Float64, "/aegis/risk", self.on_risk, 10)
        self.create_subscription(UInt64, "/aegis/visual_updates", self.on_updates, 10)
        self.create_subscription(Bool, "/aegis/visual_dropout", self.on_dropout, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_command, 10)
        self.create_timer(0.1, self.request)

    def count(self, key):
        self.counts[key] += 1

    def request(self):
        msg = Twist()
        msg.linear.x, msg.angular.z = 0.18, 0.03
        self.pub.publish(msg)

    def on_risk(self, msg):
        self.risk = msg.data
        self.risks.append([self.get_clock().now().nanoseconds, self.risk])

    def on_updates(self, msg):
        self.updates = max(self.updates, msg.data)

    def on_dropout(self, msg):
        self.dropout = msg.data
        self.dropout_rows.append([self.get_clock().now().nanoseconds, self.dropout])

    def on_command(self, msg):
        self.commands.append([self.get_clock().now().nanoseconds, msg.linear.x, msg.angular.z])
        self.moving_seen |= abs(msg.linear.x) > 1e-4
        self.halt_during_dropout |= (self.moving_seen and self.dropout and self.risk >= 0.75
                                     and abs(msg.linear.x) <= 1e-4 and abs(msg.angular.z) <= 1e-4)

    @staticmethod
    def pose(msg, stream):
        stamp = msg.header.stamp
        p = msg.pose.pose.position
        stream.append([stamp.sec * 10**9 + stamp.nanosec, p.x, p.y, p.z])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=12)
    args, ros_args = parser.parse_known_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=ros_args)
    node = Recorder()
    origin = None
    deadline = time.monotonic() + 180
    next_heartbeat = time.monotonic()
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = node.get_clock().now().nanoseconds
            if time.monotonic() >= next_heartbeat:
                print(f"heartbeat: sim_ns={now} sensors={node.counts} "
                      f"gt={len(node.gt)} est={len(node.est)} updates={node.updates} "
                      f"risk={node.risk} dropout={node.dropout}", flush=True)
                next_heartbeat = time.monotonic() + 10
            if origin is None and min(node.counts.values()) > 0 and node.gt and node.est:
                origin = now
            if origin is not None and (now - origin) / 1e9 >= args.duration:
                break
        node.pub.publish(Twist())
        for name, rows, header in (
            ("ground_truth", node.gt, ["timestamp_ns", "x", "y", "z"]),
            ("estimate", node.est, ["timestamp_ns", "x", "y", "z"]),
            ("commands", node.commands, ["timestamp_ns", "linear_x", "angular_z"]),
            ("risk", node.risks, ["timestamp_ns", "risk"]),
            ("dropout", node.dropout_rows, ["timestamp_ns", "dropout_active"]),
        ):
            with (args.output / f"{name}.csv").open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)
        movement = float(np.linalg.norm(np.array(node.gt[-1][1:]) - node.gt[0][1:])) if node.gt else 0.
        nonzero = sum(abs(c[1]) > 1e-4 for c in node.commands)
        zero_after_motion = False
        moving_seen = False
        for c in node.commands:
            moving_seen |= abs(c[1]) > 1e-4
            zero_after_motion |= moving_seen and abs(c[1]) <= 1e-4
        # Associate estimate timestamps with bracketing simulator ground truth.
        # No GT is fed back to the estimator, and no alignment is fitted.
        gt_by_t = {int(r[0]): r[1:] for r in node.gt}
        gt_t = np.array(sorted(gt_by_t), dtype=np.int64)
        gt_xyz = np.array([gt_by_t[t] for t in gt_t])
        errors = []
        for t, *xyz in node.est:
            j = int(np.searchsorted(gt_t, t))
            if 0 < j < len(gt_t) and gt_t[j] - gt_t[j-1] <= 100_000_000:
                a = (t - int(gt_t[j-1])) / (int(gt_t[j]) - int(gt_t[j-1]))
                truth = (1-a) * gt_xyz[j-1] + a * gt_xyz[j]
                errors.append(float(np.sum((np.array(xyz) - truth)**2)))
        report = {"evidence": "gazebo_physics_ros2_sensor_integration",
                  "sensor_messages": node.counts, "visual_updates": node.updates,
                  "ground_truth_samples": len(node.gt), "estimate_samples": len(node.est),
                  "nonzero_commands": nonzero, "zero_after_motion": bool(zero_after_motion),
                  "halt_during_dropout": bool(node.halt_during_dropout),
                  "ate_rmse_m_unaligned": float(np.sqrt(np.mean(errors))) if errors else None,
                  "ground_truth_associated_estimates": len(errors),
                  "ground_truth_displacement_m": movement,
                  "duration_complete": origin is not None and (node.get_clock().now().nanoseconds - origin) / 1e9 >= args.duration}
        report["passed"] = (report["duration_complete"] and min(node.counts.values()) >= 10
                            and node.updates > 0 and len(node.est) >= 10 and len(node.gt) >= 10
                            and nonzero > 0 and node.halt_during_dropout and movement > 0.01
                            and len(errors) >= 10)
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2), flush=True)
        if not report["passed"]:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
