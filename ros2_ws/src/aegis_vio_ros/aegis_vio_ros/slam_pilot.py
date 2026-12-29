"""Actual Nav2 action pilot; ground truth is only an offline evaluator."""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as RosPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, Float64MultiArray, UInt64

from aegis_vio.navigation.dynamic_clearance import moving_clearance
from aegis_vio.navigation.occlusion_trial import (
    CROSS_END_S,
    RETREAT_END_S,
    obstacle_velocity,
    visual_recovery,
)
from aegis_vio.navigation.plan_diagnostics import sampled_grid_values
from aegis_vio.navigation.scan_guard import box_clearance

GOAL = (2.2, 0.)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def angle_delta(a, b):
    return math.atan2(math.sin(b-a), math.cos(b-a))


class Pilot(Node):
    def __init__(self, obstacle_schedule="park"):
        super().__init__("nav2_pilot")
        self.obstacle_schedule = obstacle_schedule
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.plans = []
        self.plan_metadata = []
        self.plan_costmaps = []
        self.latest_costmap = None
        self.costmap_receipt_ns = None
        self.amcl_seen = False
        self.map_seen = False
        self.generated_map = None
        self.create_subscription(OccupancyGrid, "/map", self.on_generated_map,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gt, self.commands, self.path = [], [], []
        self.gt_yaw, self.wheel_yaw = [], []
        self.maneuver = None
        self.request = self.create_publisher(Twist, "/aegis/requested_cmd_vel", 10)
        self.guard_diagnostics = []
        self.risks, self.visual_updates = [], []
        self.frontend_rows = []
        self.create_subscription(Float64MultiArray, "/aegis/frontend_diagnostics", self.on_frontend, 10)
        self.create_subscription(Float64, "/aegis/risk", self.on_risk, 10)
        self.create_subscription(UInt64, "/aegis/visual_updates", self.on_visual_updates, 10)
        self.obstacle_gt = []
        self.crossing_start = None
        self.crossing_end = None
        self.obstacle_cmd = self.create_publisher(Twist, "/crossing_obstacle/cmd_vel", 10)
        self.create_subscription(Odometry, "/crossing_obstacle/ground_truth", self.on_obstacle, qos_profile_sensor_data)
        self.create_timer(.1, self.crossing_tick)
        self.scan_count = 0
        self.front_obstacle = False
        self.wheel_seen = False
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/nav/odom", self.on_wheel, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(RosPath, "/plan", self.on_path, 10)
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, retained)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_map, retained)
        self.create_subscription(Float64MultiArray, "/aegis/nav_guard_diagnostics",
                                 self.on_guard, 10)

    def on_obstacle(self, msg):
        t = msg.header.stamp
        p = msg.pose.pose.position
        self.obstacle_gt.append([t.sec*10**9+t.nanosec,p.x,p.y,p.z])

    def crossing_tick(self):
        if self.crossing_start is None:
            return
        elapsed = (self.get_clock().now().nanoseconds-self.crossing_start)*1e-9
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = obstacle_velocity(elapsed, self.obstacle_schedule)
        if elapsed >= CROSS_END_S and self.crossing_end is None:
            self.crossing_end = self.get_clock().now().nanoseconds
        self.obstacle_cmd.publish(cmd)

    def on_generated_map(self, msg):
        if msg.header.frame_id == "map" and len(msg.data) == msg.info.width * msg.info.height:
            self.generated_map = msg

    def on_frontend(self, msg):
        if len(msg.data) == 5:
            self.frontend_rows.append([self.get_clock().now().nanoseconds, *msg.data])

    def on_risk(self, msg):
        self.risks.append([self.get_clock().now().nanoseconds, float(msg.data)])

    def on_visual_updates(self, msg):
        self.visual_updates.append([self.get_clock().now().nanoseconds, int(msg.data)])

    def on_path(self, msg):
        if msg.header.frame_id == "map" and len(msg.poses) >= 2:
            self.path = [[v.pose.position.x, v.pose.position.y] for v in msg.poses]
            self.plans.append(self.path)
            self.plan_metadata.append((msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec,
                                       self.get_clock().now().nanoseconds, msg.header.frame_id))
            # Keep only references to the grid current at receipt; analysis runs after mission.
            self.plan_costmaps.append((self.latest_costmap, self.costmap_receipt_ns))

    def on_amcl(self, _):
        self.amcl_seen = True

    def on_map(self, msg):
        self.latest_costmap = msg
        self.costmap_receipt_ns = self.get_clock().now().nanoseconds
        self.map_seen = any(value >= 99 for value in msg.data)

    def on_guard(self, msg):
        if len(msg.data) == 7:
            self.guard_diagnostics.append([self.get_clock().now().nanoseconds, *msg.data])

    def on_wheel(self, msg):
        self.wheel_seen = True
        t = msg.header.stamp
        self.wheel_yaw.append([t.sec*10**9+t.nanosec, yaw(msg.pose.pose.orientation)])

    def on_gt(self, msg):
        p = msg.pose.pose.position
        t = msg.header.stamp
        self.gt.append([t.sec*10**9+t.nanosec, p.x, p.y, p.z])
        self.gt_yaw.append([t.sec*10**9+t.nanosec, yaw(msg.pose.pose.orientation)])

    def on_scan(self, msg):
        self.scan_count += 1
        for i, value in enumerate(msg.ranges):
            a = msg.angle_min+i*msg.angle_increment
            if abs(a) < .20 and math.isfinite(value) and .55 < value < 1.2:
                self.front_obstacle = True

    def on_cmd(self, msg):
        self.commands.append([self.get_clock().now().nanoseconds,
                              msg.linear.x, msg.angular.z])


def wait(node, future, deadline):
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if not future.done():
        raise TimeoutError("Nav2 action timed out")
    return future.result()


def turn_command(node, seconds, w):
    """Fixed-duration command, independent of GT or odometry feedback."""
    start = node.get_clock().now().nanoseconds
    deadline = time.monotonic()+15
    next_cmd = 0.
    while node.get_clock().now().nanoseconds-start < seconds*1e9:
        if time.monotonic() > deadline:
            raise TimeoutError("Turn preflight timed out")
        if time.monotonic() >= next_cmd:
            cmd = Twist()
            cmd.angular.z = w
            node.request.publish(cmd)
            next_cmd = time.monotonic()+.08
        rclpy.spin_once(node, timeout_sec=.03)


def check_maneuver(node):
    """Test actual physical and wheel yaw response; GT is evaluator only."""
    if not node.gt_yaw or not node.wheel_yaw:
        raise RuntimeError("Missing odometry for maneuver preflight")
    before = [node.gt_yaw[-1][1], node.wheel_yaw[-1][1]]
    turn_command(node, 2., .4)
    turn_command(node, .5, 0.)
    mid = [node.gt_yaw[-1][1], node.wheel_yaw[-1][1]]
    turn_command(node, 2., -.4)
    turn_command(node, .5, 0.)
    after = [node.gt_yaw[-1][1], node.wheel_yaw[-1][1]]
    node.maneuver = {"positive_gt_yaw_rad": angle_delta(before[0], mid[0]),
                     "positive_nav_odom_yaw_rad": angle_delta(before[1], mid[1]),
                     "negative_gt_yaw_rad": angle_delta(mid[0], after[0]),
                     "negative_nav_odom_yaw_rad": angle_delta(mid[1], after[1])}
    node.maneuver["passed"] = bool(
        min(node.maneuver["positive_gt_yaw_rad"], node.maneuver["positive_nav_odom_yaw_rad"]) > .25
        and max(node.maneuver["negative_gt_yaw_rad"], node.maneuver["negative_nav_odom_yaw_rad"]) < -.25)
    print("Physical turn preflight:", json.dumps(node.maneuver), flush=True)
    if not node.maneuver["passed"]:
        raise RuntimeError("Physical turn preflight failed")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--require-vio", choices=("true", "false"), default="false")
    p.add_argument("--use-amcl", choices=("true", "false"), default="true")
    p.add_argument("--slam", action="store_true")
    p.add_argument("--dynamic", action="store_true")
    p.add_argument("--obstacle-schedule", choices=("park", "retreat"), default="park")
    p.add_argument("--odom-source", choices=("wheel", "vio"), default="wheel")
    args, ros_args = p.parse_known_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=ros_args)
    node = Pilot(args.obstacle_schedule)
    status, error, active = None, None, None
    try:
        deadline = time.monotonic()+80
        ready_at = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            ready = (node.nav.server_is_ready() and node.map_seen
                     and (args.use_amcl == "false" or node.amcl_seen)
                     and node.wheel_seen and node.front_obstacle and node.scan_count >= 10
                     and (not args.slam or node.generated_map is not None)
                     and (not args.dynamic or len(node.obstacle_gt) >= 10))
            if ready:
                ready_at = ready_at or time.monotonic()
                if time.monotonic()-ready_at >= 3:
                    break
            else:
                ready_at = None
        else:
            raise TimeoutError("Nav2 or sensor readiness failed")
        if args.require_vio == "false":
            check_maneuver(node)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = GOAL
        goal.pose.orientation.w = 1.
        request = NavigateToPose.Goal()
        request.pose = goal
        active = wait(node, node.nav.send_goal_async(request), time.monotonic()+15)
        if not active.accepted:
            raise RuntimeError("NavigateToPose rejected goal")
        if args.dynamic:
            node.crossing_start = node.get_clock().now().nanoseconds
        response = wait(node, active.get_result_async(), time.monotonic()+180)
        status = int(response.status)
        active = None
    except Exception as exc:  # noqa: BLE001 - record all action-client failures
        error = repr(exc)
        print(error, flush=True)
    finally:
        if active is not None and active.accepted:
            try:
                wait(node, active.cancel_goal_async(), time.monotonic()+5)
            except Exception as exc:  # noqa: BLE001 - cancellation is best effort
                print(f"Goal cancellation failed: {exc!r}", flush=True)
        node.obstacle_cmd.publish(Twist())
        for name, rows, header in (
            ("obstacle_ground_truth", node.obstacle_gt, ["timestamp_ns", "x", "y", "z"]),
            ("ground_truth", node.gt, ["timestamp_ns", "x", "y", "z"]),
            ("commands", node.commands, ["timestamp_ns", "v", "w"]),
            ("nav2_path", node.path, ["x", "y"]),
            ("ground_truth_yaw", node.gt_yaw, ["timestamp_ns", "yaw_rad"]),
            ("wheel_yaw", node.wheel_yaw, ["timestamp_ns", "yaw_rad"]),
            ("vio_risk", node.risks, ["timestamp_ns", "risk"]),
            ("frontend", node.frontend_rows, ["receipt_timestamp_ns", "left", "right", "ratio_matches", "epipolar_matches", "landmarks"]),
            ("visual_updates", node.visual_updates, ["timestamp_ns", "accepted_updates"]),
            ("guard_diagnostics", node.guard_diagnostics,
             ["timestamp_ns", "requested_v", "requested_w", "applied_v", "applied_w",
              "radial_clearance", "forward_clearance", "fresh"]),
        ):
            with (args.output/f"{name}.csv").open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)
        gt = np.asarray(node.gt, float)
        path = np.asarray(node.path, float)
        goal_error = float(np.linalg.norm(gt[-1, 1:3]-GOAL)) if len(gt) else None
        clearance = float(box_clearance(gt[:, 1:3]).min()) if len(gt) else None
        # Preserve every plan, including failed plans, for offline frame/map investigation.
        with (args.output/"plan_clearance.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["plan_index", "stamp_ns", "receipt_ns", "frame_id",
                             "min_sampled_box_clearance_m", "min_x", "min_y"])
            for index, (plan, metadata) in enumerate(zip(node.plans, node.plan_metadata)):
                distances = box_clearance(plan)
                nearest = int(np.argmin(distances))
                writer.writerow([index, *metadata, float(distances[nearest]), *plan[nearest]])
        # Diagnostic only: a recent received costmap is not a synchronized
        # footprint collision test and does not replace the original criterion.
        with (args.output/"plan_grid_samples.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["plan_index", "point_index", "plan_stamp_ns", "plan_receipt_ns",
                             "costmap_stamp_ns", "costmap_receipt_age_ns", "map_x", "map_y",
                             "published_grid_value"])
            for index, (plan, metadata, snapshot) in enumerate(
                    zip(node.plans, node.plan_metadata, node.plan_costmaps)):
                stamp, receipt, frame = metadata
                grid, grid_receipt = snapshot
                age = receipt-grid_receipt if grid_receipt is not None else None
                values = [None]*len(plan)
                grid_stamp = None
                if grid is not None:
                    grid_stamp = grid.header.stamp.sec*10**9 + grid.header.stamp.nanosec
                    if frame == grid.header.frame_id and age is not None and 0 <= age <= 500_000_000:
                        try:
                            info = grid.info
                            values = sampled_grid_values(
                                plan, grid.data, info.width, info.height, info.resolution,
                                (info.origin.position.x, info.origin.position.y),
                                yaw(info.origin.orientation)).tolist()
                        except ValueError:
                            pass
                for point, ((x, y), value) in enumerate(zip(plan, values)):
                    writer.writerow([index, point, stamp, receipt, grid_stamp, age, x, y, value])
        path_clearance = min(float(box_clearance(p).min()) for p in node.plans) if node.plans else None
        map_stats = None
        if args.slam and node.generated_map is not None:
            m = node.generated_map
            grid = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
            np.save(args.output / "slam_occupancy.npy", grid)
            map_stats = {"width": m.info.width, "height": m.info.height,
                         "resolution_m": m.info.resolution,
                         "origin_xy": [m.info.origin.position.x, m.info.origin.position.y],
                         "origin_yaw_rad": yaw(m.info.origin.orientation),
                         "free_cells": int(np.count_nonzero(grid == 0)),
                         "occupied_cells": int(np.count_nonzero(grid >= 65)),
                         "unknown_cells": int(np.count_nonzero(grid < 0))}
        dynamic_stats = None
        if args.dynamic and node.crossing_start is not None:
            try:
                robot_rows = [r for r in node.gt if r[0] >= node.crossing_start]
                obstacle_rows = [r for r in node.obstacle_gt if r[0] >= node.crossing_start]
                dynamic_stats = moving_clearance(robot_rows, obstacle_rows)
            except ValueError as exc:
                dynamic_stats = {"error": str(exc)}
        recovery = (visual_recovery(node.frontend_rows, node.risks, node.commands, node.crossing_start)
                    if node.crossing_start is not None else None)
        retreat = None
        if args.dynamic and args.obstacle_schedule == "retreat" and node.crossing_start is not None:
            samples = [r for r in node.obstacle_gt if r[0] >= node.crossing_start]
            retreat = {"measured_x_displacement_m": samples[-1][1]-samples[0][1] if len(samples) >= 2 else None,
                       "schedule_elapsed": node.get_clock().now().nanoseconds-node.crossing_start >= RETREAT_END_S*1e9}
        result = {"dynamic_obstacle": dynamic_stats,
                  "obstacle_schedule": args.obstacle_schedule if args.dynamic else None,
                  "visual_recovery": recovery, "retreat": retreat,
                  "evidence": "native_nav2_planner_controller_gazebo_lidar",
                  "controller": "regulated_pure_pursuit", "guard_diagnostic_samples": len(node.guard_diagnostics),
                  "localization_source": (f"slam_toolbox_{args.odom_source}" if args.slam else
                                          "amcl_lidar_map" if args.use_amcl == "true" else "wheel_odometry_known_map"),
                  "generated_map": map_stats,
                  "vio_risk_samples": len(node.risks),
                  "frontend_samples": len(node.frontend_rows),
                  "frontend_median_landmarks": float(np.median([r[5] for r in node.frontend_rows])) if node.frontend_rows else None,
                  "frontend_frames_at_least_8_landmarks": sum(r[5] >= 8 for r in node.frontend_rows),
                  "accepted_visual_updates": max((row[1] for row in node.visual_updates), default=0),
                  "odometry_source": args.odom_source,
                  "navigation_action": "NavigateToPose", "plan_count": len(node.plans),
                  "physical_turn_preflight": node.maneuver,
                  "map_seen": node.map_seen, "amcl_seen": node.amcl_seen, "require_vio": args.require_vio == "true",
                  "goal_xy": GOAL, "action_status": status, "error": error,
                  "scan_messages": node.scan_count, "front_obstacle_observed": node.front_obstacle,
                  "ground_truth_samples": len(gt), "path_poses": len(path),
                  "goal_error_m": goal_error, "sampled_box_clearance_m": clearance,
                  "planned_box_clearance_m": path_clearance,
                  "nonzero_commands": sum(abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4 for c in node.commands)}
        result["passed"] = bool(error is None and status == GoalStatus.STATUS_SUCCEEDED
                                and node.front_obstacle and node.map_seen and len(gt) >= 30 and len(path) >= 2
                                and (args.use_amcl == "false" or node.amcl_seen)
                                and goal_error is not None and goal_error <= .30
                                and clearance is not None and clearance >= 0
                                and path_clearance is not None and path_clearance >= 0
                                and result["nonzero_commands"] > 0
                                and (args.require_vio == "false" or (
                                    result["vio_risk_samples"] > 0 and result["accepted_visual_updates"] > 0))
                                and (not args.slam or (map_stats is not None and
                                     map_stats["free_cells"] > 100 and map_stats["occupied_cells"] > 10)))
        if args.dynamic:
            result["passed"] = bool(result["passed"] and dynamic_stats is not None
                and "error" not in dynamic_stats and node.crossing_end is not None
                and dynamic_stats["association_fraction"] >= .95
                and dynamic_stats["obstacle_y_span_m"] >= 2.0
                and dynamic_stats["obstacle_crossed_y_zero"]
                and dynamic_stats["min_center_distance_m"] <= 1.0
                and dynamic_stats["min_sampled_clearance_m"] >= 0.)
        if args.dynamic and args.obstacle_schedule == "retreat":
            result["passed"] = bool(result["passed"] and retreat is not None
                and retreat["schedule_elapsed"] and retreat["measured_x_displacement_m"] is not None
                and retreat["measured_x_displacement_m"] >= 1.0)
        (args.output/"report.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
        print(json.dumps(result, indent=2, allow_nan=False), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
        if not result["passed"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
