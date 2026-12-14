"""Fail-closed simulation command gate, not certified obstacle avoidance."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64


class Guard(Node):
    def __init__(self):
        super().__init__("aegis_guard")
        self.risk, self.request = 1.0, Twist()
        self.risk_time = self.cmd_time = -float("inf")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Float64, "/aegis/risk", self.on_risk, 10)
        self.create_subscription(Twist, "/aegis/requested_cmd_vel", self.on_command, 10)
        # Explicit steady-clock watchdog, even if the simulator clock stalls.
        from rclpy.clock import Clock, ClockType
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_risk(self, msg):
        self.risk, self.risk_time = msg.data, time.monotonic()

    def on_command(self, msg):
        self.request, self.cmd_time = msg, time.monotonic()

    def tick(self):
        now = time.monotonic()
        out = Twist()
        if (now - self.risk_time < 1 and now - self.cmd_time < 1
                and math.isfinite(self.risk) and 0 <= self.risk < 0.75
                and math.isfinite(self.request.linear.x) and math.isfinite(self.request.angular.z)):
            scale = min(1., (0.75 - self.risk) / 0.4)
            out.linear.x = max(-0.2, min(0.2, self.request.linear.x)) * scale
            out.angular.z = max(-0.2, min(0.2, self.request.angular.z)) * scale
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
