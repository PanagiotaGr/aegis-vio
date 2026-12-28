"""Experimental frontier explorer; Nav2 and existing guard own motion."""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener


class Explorer(Node):
    def __init__(self):
        super().__init__("frontier_explorer")
        self.grid = None
        self.busy = False
        self.risk = 1.
        self.risk_time = -float("inf")
        self.blacklist = []
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, qos)
        self.create_subscription(Float64, "/aegis/risk", self.risk_callback, 10)
        self.create_timer(2., self.tick)

    def map_callback(self, msg):
        self.grid = msg

    def risk_callback(self, msg):
        self.risk = float(msg.data)
        self.risk_time = time.monotonic()

    def tick(self):
        if self.busy or self.grid is None or not self.client.server_is_ready():
            return
        if time.monotonic()-self.risk_time > 2 or not math.isfinite(self.risk) or self.risk > .8:
            return
        m = self.grid
        try:
            t = self.tf.lookup_transform(m.header.frame_id, "base_link", rclpy.time.Time())
        except Exception:
            return
        p = t.transform.translation
        a = np.asarray(m.data).reshape(m.info.height, m.info.width)
        from scipy.ndimage import binary_dilation, uniform_filter, distance_transform_edt
        free = a == 0
        unknown = a < 0
        clearance = distance_transform_edt(free)*m.info.resolution
        frontier = free & binary_dilation(unknown)
        # Stand off from unknown cells; score nearby unknown area.
        candidates = free & (clearance >= .22) & binary_dilation(frontier, iterations=max(1, int(.6/m.info.resolution)))
        gain = uniform_filter(unknown.astype(float), size=max(3, int(1.5/m.info.resolution)))
        ys, xs = np.where(candidates)
        o = m.info.origin
        yaw = 2*math.atan2(o.orientation.z, o.orientation.w)
        best = None
        for y, x in zip(ys, xs):
            dx, dy = (x+.5)*m.info.resolution, (y+.5)*m.info.resolution
            wx = o.position.x+math.cos(yaw)*dx-math.sin(yaw)*dy
            wy = o.position.y+math.sin(yaw)*dx+math.cos(yaw)*dy
            d = math.hypot(wx-p.x, wy-p.y)
            if d < .4 or any(math.hypot(wx-bx, wy-by)<.5 for bx, by in self.blacklist):
                continue
            score = 4*gain[y,x]-(.3+.5*self.risk)*d
            if best is None or score > best[0]:
                best = (score, wx, wy)
        if best is None:
            return
        _, x, y = best
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = m.header.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        heading = math.atan2(y-p.y, x-p.x)
        goal.pose.pose.orientation.z = math.sin(heading/2)
        goal.pose.pose.orientation.w = math.cos(heading/2)
        self.busy = True
        self.client.send_goal_async(goal).add_done_callback(lambda f: self.accepted(f, x, y))

    def accepted(self, future, x, y):
        try:
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(lambda f: self.finished(f, x, y))
                return
        except Exception:
            pass
        self.blacklist.append((x, y))
        self.busy = False

    def finished(self, future, x, y):
        try:
            success = future.result().status == 4
        except Exception:
            success = False
        if not success:
            self.blacklist.append((x, y))
        self.busy = False


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
