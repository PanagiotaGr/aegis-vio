"""Separate simulation-only LiDAR and estimator-health command watchdog."""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, Float64MultiArray

from aegis_vio.navigation.scan_guard import gated_velocity, laser_clearance


class Guard(Node):
    def __init__(self):
        super().__init__("nav_lidar_guard")
        self.declare_parameter("require_vio", True)
        self.require_vio = self.get_parameter("require_vio").value
        self.risk, self.request, self.clearance = 1., Twist(), (0., 0.)
        self.risk_time = self.cmd_time = self.scan_time = -float("inf")
        self.scan_stamp = None
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.diagnostic = self.create_publisher(Float64MultiArray, "/aegis/nav_guard_diagnostics", 10)
        self.create_subscription(Float64, "/aegis/risk", self.on_risk, 10)
        self.create_subscription(Twist, "/aegis/requested_cmd_vel", self.on_cmd, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_risk(self, msg):
        self.risk, self.risk_time = msg.data, time.monotonic()

    def on_cmd(self, msg):
        self.request, self.cmd_time = msg, time.monotonic()

    def on_scan(self, msg):
        self.clearance = laser_clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                         msg.range_min, msg.range_max)
        self.scan_time = time.monotonic()
        self.scan_stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

    def tick(self):
        now = time.monotonic()
        age = (self.get_clock().now().nanoseconds-self.scan_stamp)*1e-9 if self.scan_stamp is not None else float("inf")
        fresh = (now-self.scan_time < .6 and now-self.cmd_time < 1.
                 and -.05 <= age < .5
                 and (not self.require_vio or now-self.risk_time < 1.))
        v, w = gated_velocity(self.request.linear.x, self.request.angular.z,
                              self.clearance, self.risk, fresh, self.require_vio)
        out = Twist()
        out.linear.x, out.angular.z = v, w
        self.pub.publish(out)
        # Actual input/output, freshness and clearances for offline diagnosis.
        self.diagnostic.publish(Float64MultiArray(data=[
            float(self.request.linear.x), float(self.request.angular.z), v, w,
            float(self.clearance[0]), float(self.clearance[1]), float(fresh)]))


def main():
    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError as exc:
        if node.context.ok() or not any(message in str(exc) for message in ("context is invalid", "context is not valid")):
            raise
    finally:
        try:
            # Best-effort zero while publishing is still possible.
            if node.context.ok():
                node.pub.publish(Twist())
        except rclpy_implementation.RCLError as exc:
            if node.context.ok() or not any(message in str(exc) for message in ("context is invalid", "context is not valid")):
                raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
