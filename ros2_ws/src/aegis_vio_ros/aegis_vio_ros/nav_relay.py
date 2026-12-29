"""Select wheel or experimental VIO odometry, never ground truth."""
import json
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from aegis_vio.navigation.scan_sync import ScanSync
from aegis_vio.navigation.slam_health_gate import SlamHealthGate


class Relay(Node):
    def __init__(self):
        super().__init__("nav_sensor_relay")
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/nav/odom", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.slam_scan_pub = self.create_publisher(LaserScan, "/scan_slam", qos_profile_sensor_data)
        self.declare_parameter("odom_source", "wheel")
        source = self.get_parameter("odom_source").value
        if source not in ("wheel", "vio"):
            raise ValueError("odom_source must be wheel or vio")
        self.last_stamp = -1
        self.source = source
        self.sync = ScanSync()
        self.declare_parameter("slam_health_gate", False)
        self.health_gate = SlamHealthGate() if (source == "vio" and self.get_parameter("slam_health_gate").value) else None
        self.health_rejected = 0
        if self.health_gate is not None:
            self.create_subscription(String, "/aegis/visual_health", self.on_health, 10)
        self.create_timer(5., self.log_sync)
        self.create_subscription(Odometry, "/wheel/odom" if source == "wheel" else "/aegis/odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan_raw", self.scan, qos_profile_sensor_data)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "base_scan"
        transform.transform.translation.z = .18
        transform.transform.rotation.w = 1.
        self.static.sendTransform(transform)

    def odom(self, msg):
        # Both sources use known initial spawn axes. No GT or wheel fallback.
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if stamp <= self.last_stamp or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.w, q.x, q.y, q.z)):
            return
        self.last_stamp = stamp
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
        msg.pose.pose.position.z = 0.
        q.x, q.y, q.z, q.w = 0., 0., math.sin(yaw/2), math.cos(yaw/2)
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        p = msg.pose.pose.position
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.rotation = q
        self.tf.sendTransform(transform)
        self.odom_pub.publish(msg)
        if self.source == "vio":
            self.flush_scans()

    def scan(self, msg):
        # This topic is exclusively bridged from the fixed base-mounted lidar.
        msg.header.frame_id = "base_scan"
        # The safety guard and Nav2 costmaps always get the original scan immediately.
        self.scan_pub.publish(msg)
        if self.source == "wheel":
            self.slam_scan_pub.publish(msg)
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.sync.append(stamp, msg)
        self.flush_scans()

    def on_health(self, msg):
        try:
            self.health_gate.update(json.loads(msg.data))
        except (ValueError, TypeError):
            self.health_gate.reset()
        self.flush_scans()

    def flush_scans(self):
        now = self.get_clock().now().nanoseconds
        limit = self.last_stamp
        if self.health_gate is not None:
            limit = min(limit, self.health_gate.state_ns if self.health_gate.state_ns is not None else -1)
        for stamp, msg in self.sync.release(limit, now):
            if self.health_gate is not None and not self.health_gate.allows(stamp, now):
                self.health_rejected += 1
                continue
            self.slam_scan_pub.publish(msg)

    def log_sync(self):
        if self.source == "vio":
            self.flush_scans()
            self.get_logger().info(
                f"scan_sync queued={len(self.sync.pending)} forwarded={self.sync.forwarded} "
                f"dropped={self.sync.dropped} last_odom_ns={self.last_stamp} "
                f"last_scan_ns={self.sync.latest_scan} health_rejected={self.health_rejected}")

def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError as exc:
        if node.context.ok() or not any(message in str(exc) for message in ("context is invalid", "context is not valid")):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
