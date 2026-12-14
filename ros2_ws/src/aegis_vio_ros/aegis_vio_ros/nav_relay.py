"""Select wheel or experimental VIO odometry, never ground truth."""
import math
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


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
        self.pending_scans = deque()
        self.last_scan_stamp = -1
        self.scan_dropped = 0
        self.scan_forwarded = 0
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
        if stamp <= self.last_scan_stamp:
            self.scan_dropped += 1
            return
        self.last_scan_stamp = stamp
        self.pending_scans.append((stamp, msg))
        # Bounded by message count and time even if VIO stops producing odometry.
        while self.pending_scans and (len(self.pending_scans) > 20 or stamp - self.pending_scans[0][0] > 2_000_000_000):
            self.pending_scans.popleft()
            self.scan_dropped += 1
        self.flush_scans()

    def flush_scans(self):
        now = self.get_clock().now().nanoseconds
        while self.pending_scans and self.pending_scans[0][0] <= self.last_stamp:
            stamp, msg = self.pending_scans.popleft()
            # Never refresh stale scans by rewriting their original timestamp.
            if not 0 <= now - stamp < 500_000_000:
                self.scan_dropped += 1
                continue
            self.slam_scan_pub.publish(msg)
            self.scan_forwarded += 1

    def log_sync(self):
        if self.source == "vio":
            self.get_logger().info(f"scan_sync queued={len(self.pending_scans)} forwarded={self.scan_forwarded} dropped={self.scan_dropped} last_odom_ns={self.last_stamp} last_scan_ns={self.last_scan_stamp}")


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
