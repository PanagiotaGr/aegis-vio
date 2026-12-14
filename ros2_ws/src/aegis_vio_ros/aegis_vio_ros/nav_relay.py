"""Wheel-odometry navigation baseline; VIO and truth remain separate."""
import math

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
        self.create_subscription(Odometry, "/wheel/odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan_raw", self.scan, qos_profile_sensor_data)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "base_scan"
        transform.transform.translation.z = .18
        transform.transform.rotation.w = 1.
        self.static.sendTransform(transform)

    def odom(self, msg):
        # The Gazebo differential-drive odometry uses its initial axes.
        # Project onto the planar navigation frame; never read GT here.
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

    def scan(self, msg):
        # This topic is exclusively bridged from the fixed base-mounted lidar.
        msg.header.frame_id = "base_scan"
        self.scan_pub.publish(msg)


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
