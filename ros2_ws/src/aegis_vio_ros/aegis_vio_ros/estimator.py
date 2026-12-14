"""Live camera/IMU ROS node; never subscribes to ground truth or wheel odometry."""
import heapq
import itertools
import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, Float64, Float64MultiArray, String, UInt64

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.estimation.ground_inertial import GroundConstrainedInertial
from aegis_vio.estimation.stereo_inertial import StereoInertial
from aegis_vio.estimation.structureless_inertial import StructurelessInertial
from aegis_vio.frontend.stereo_vo import StereoVO
from aegis_vio.navigation.estimate_health import effective_risk, fresh_stamp, imu_gap_valid


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


class Estimator(Node):
    def __init__(self):
        super().__init__("aegis_estimator")
        cv2.setNumThreads(1)
        self.declare_parameter("dropout", True)
        self.declare_parameter("dropout_start_s", 5.0)
        self.declare_parameter("dropout_duration_s", 2.0)
        self.dropout_start = float(self.get_parameter("dropout_start_s").value)
        self.dropout_duration = float(self.get_parameter("dropout_duration_s").value)
        if not (0 <= self.dropout_start <= 120 and 0 < self.dropout_duration <= 10):
            raise ValueError("Invalid simulation dropout interval")
        self.declare_parameter("backend", "chained")
        self.declare_parameter("blur_pixels", 0)
        self.blur_pixels = self.get_parameter("blur_pixels").value
        if self.blur_pixels not in (0, 9):
            raise ValueError("Expected 0 or 9 pixel horizontal image filter")
        backend = self.get_parameter("backend").value
        if backend not in ("chained", "structureless", "ground"):
            raise ValueError("Unknown estimator backend")
        self.dropout = self.get_parameter("dropout").value
        # Known initial simulated spawn pose, not subscribed ground truth.
        state = VIOState(p_wb=np.array([0., 0., 0.15]))
        T_w_b = np.eye(4)
        T_w_b[:3, 3] = state.p_wb
        optical = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
        transforms = []
        for y in (0.06, -0.06):
            T = np.eye(4)
            T[:3, :3] = optical
            T[:3, 3] = [0.19, y, 0.08]
            transforms.append(T)
        f = 160 / np.tan(1.1 / 2)
        K = np.array([[f, 0, 159.5], [0, f, 119.5], [0, 0, 1.]])
        vo = StereoVO(K, np.zeros(5), K, np.zeros(5), *transforms, (320, 240), T_w_b)
        cls = {"structureless": StructurelessInertial, "chained": StereoInertial,
               "ground": GroundConstrainedInertial}[backend]
        self.engine = cls(vo, ErrorStateEKF(state))
        self.get_logger().info(f"Estimator backend: {backend}")
        self.bridge = CvBridge()
        self.filtered_count = 0
        self.filtered_pub = [self.create_publisher(Image, f"/aegis/stress/{side}/image", qos_profile_sensor_data)
                             for side in ("left", "right")] if self.blur_pixels else []
        self.pending = [{}, {}]
        self.events = []
        self.counter = itertools.count()
        self.latest_imu = None
        self.imu_received = 0
        self.last_processed_imu = None
        self.max_processed_imu_gap_ns = 0
        self.max_imu_arrival_gap_ns = 0
        self.late_events = 0
        self.failure_reason = None
        self.last_gyro = np.zeros(3)
        self.origin = None
        self.failed = False
        self.image_counts = [0, 0]
        self.pair_count = self.processed_pairs = 0
        self.create_timer(5.0, self.log_sensor_health)
        self.pub = self.create_publisher(Odometry, "/aegis/odom", 10)
        self.risk_pub = self.create_publisher(Float64, "/aegis/risk", 10)
        self.count_pub = self.create_publisher(UInt64, "/aegis/visual_updates", 10)
        self.frontend_pub = self.create_publisher(Float64MultiArray, "/aegis/frontend_diagnostics", 10)
        self.dropout_pub = self.create_publisher(Bool, "/aegis/visual_dropout", 10)
        self.health_pub = self.create_publisher(String, "/aegis/visual_health", 10)
        # Gazebo bridge advertises reliable IMU; allow a bounded backlog during vision work.
        imu_qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Imu, "/imu/data", self.on_imu, imu_qos)
        for i, side in enumerate(("left", "right")):
            self.create_subscription(Image, f"/camera/{side}/image_raw",
                                     lambda msg, index=i: self.on_image(msg, index),
                                     qos_profile_sensor_data)
        self.create_timer(0.05, self.process)

    def log_sensor_health(self):
        t, visual = self.engine.time_ns, self.engine.last_visual_ns
        age = float("inf") if t is None or visual is None else (t-visual)*1e-9
        trace = float(np.trace(self.engine.ekf.state.position_covariance))
        lag = float("inf") if t is None else (self.get_clock().now().nanoseconds-t)*1e-9
        self.get_logger().info(
            f"sensor_health left={self.image_counts[0]} right={self.image_counts[1]} "
            f"paired={self.pair_count} processed={self.processed_pairs} "
            f"accepted={self.engine.visual_updates} quality={self.engine.quality:.3f} "
            f"risk={self.effective_risk():.3f} failed={self.failed} "
            f"imu_received={self.imu_received} max_imu_arrival_gap_ns={self.max_imu_arrival_gap_ns} "
            f"late_events={self.late_events} event_queue={len(self.events)} "
            f"max_processed_imu_gap_ns={self.max_processed_imu_gap_ns} failure={self.failure_reason!r} "
            f"visual_age_s={age:.3f} position_cov_trace_m2={trace:.6g} "
            f"estimate_lag_s={lag:.3f} nis={self.engine.nis} "
            f"nis_dof={getattr(self.engine, 'nis_dof', 3)} "
            f"frontend={self.engine.vo.frame_diagnostics}")

    def effective_risk(self):
        raw = 1.0 if self.failed else self.engine.risk()
        return effective_risk(raw, self.failed, self.get_clock().now().nanoseconds,
                              self.latest_imu, self.engine.time_ns)

    def enqueue(self, t, kind, value):
        if self.failed:
            return
        if len(self.events) >= 512:
            self.failed = True
            self.failure_reason = "Sensor event queue exceeded 512 entries; reinitialization required"
            self.events.clear()
            self.get_logger().error(self.failure_reason)
            return
        heapq.heappush(self.events, (t, kind, next(self.counter), value))

    def on_imu(self, msg):
        t = stamp_ns(msg.header)
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.imu_received += 1
        if self.latest_imu is not None:
            self.max_imu_arrival_gap_ns = max(self.max_imu_arrival_gap_ns, t-self.latest_imu)
        self.enqueue(t, 0, ([a.x, a.y, a.z], [w.x, w.y, w.z]))
        self.latest_imu = max(t, self.latest_imu or t)

    def on_image(self, msg, index):
        t = stamp_ns(msg.header)
        self.image_counts[index] += 1
        self.pending[index][t] = msg
        other = self.pending[1-index]
        if t in other:
            pair = [self.pending[i].pop(t) for i in range(2)]
            self.pair_count += 1
            self.enqueue(t, 1, pair)
        for cache in self.pending:
            for old in list(cache):
                if old < t - 500_000_000:
                    del cache[old]

    def process(self):
        if self.latest_imu is None:
            self.risk_pub.publish(Float64(data=1.0))
            return
        watermark = self.latest_imu - 150_000_000
        try:
            # Yield to DDS callbacks instead of draining an unbounded vision backlog.
            budget = time.monotonic() + .025
            while self.events and self.events[0][0] <= watermark and time.monotonic() < budget:
                t, kind, _, value = heapq.heappop(self.events)
                if self.failed:
                    continue
                if self.engine.time_ns is not None and t < self.engine.time_ns:
                    self.late_events += 1
                    continue
                if kind == 0:
                    if self.last_processed_imu is not None:
                        if t == self.last_processed_imu:
                            continue
                        self.max_processed_imu_gap_ns = max(self.max_processed_imu_gap_ns, t-self.last_processed_imu)
                    if not imu_gap_valid(self.last_processed_imu, t):
                        raise ValueError(f'IMU continuity failure: previous={self.last_processed_imu} current={t}')
                    self.engine.push_imu(t, *value)
                    self.last_processed_imu = t
                    self.last_gyro = np.asarray(value[1], dtype=float)
                    if self.origin is None:
                        self.origin = t
                elif self.origin is not None:
                    elapsed = (t - self.origin) * 1e-9
                    if self.dropout and self.dropout_start <= elapsed < self.dropout_start+self.dropout_duration:
                        continue
                    images = [self.bridge.imgmsg_to_cv2(m, desired_encoding="mono8") for m in value]
                    self.processed_pairs += 1
                    if self.blur_pixels:
                        images = [cv2.blur(im, (self.blur_pixels, 1)) for im in images]
                        for im, original, pub in zip(images, value, self.filtered_pub):
                            filtered = self.bridge.cv2_to_imgmsg(im, encoding="mono8")
                            filtered.header = original.header
                            pub.publish(filtered)
                        self.filtered_count += 1
                    self.engine.push_stereo(t, *images)
                    d = self.engine.vo.frame_diagnostics
                    self.frontend_pub.publish(Float64MultiArray(data=[float(d[k]) for k in ("left", "right", "ratio_matches", "epipolar_matches", "landmarks")]))
        except Exception as exc:
            # A publisher can race context invalidation during normal teardown.
            if (isinstance(exc, rclpy_implementation.RCLError)
                    and not self.context.ok() and any(message in str(exc) for message in ("context is invalid", "context is not valid"))):
                raise
            self.failed = True
            self.failure_reason = f"{exc}; event_ns={t} kind={kind} state_ns={self.engine.time_ns} latest_imu_ns={self.latest_imu}"
            self.get_logger().error(f"Estimator failed; guard remains halted: {self.failure_reason}")
        risk = self.effective_risk()
        self.risk_pub.publish(Float64(data=float(risk)))
        self.count_pub.publish(UInt64(data=self.engine.visual_updates))
        active = (self.dropout and self.origin is not None and self.engine.time_ns is not None
                  and self.dropout_start <= (self.engine.time_ns - self.origin) * 1e-9
                  < self.dropout_start+self.dropout_duration)
        self.dropout_pub.publish(Bool(data=bool(active)))
        # One diagnostic sample from the same process tick. Separate DDS topics
        # can arrive in a different order at a recorder near state transitions.
        self.health_pub.publish(String(data=json.dumps({
            "clock_ns": self.get_clock().now().nanoseconds,
            "state_ns": self.engine.time_ns, "dropout": bool(active),
            "risk": float(risk), "accepted_updates": self.engine.visual_updates,
        }, allow_nan=False)))
        if self.engine.time_ns is None or self.failed:
            return
        if not fresh_stamp(self.get_clock().now().nanoseconds, self.engine.time_ns):
            return
        s = self.engine.ekf.state
        msg = Odometry()
        msg.header.stamp.sec = self.engine.time_ns // 10**9
        msg.header.stamp.nanosec = self.engine.time_ns % 10**9
        msg.header.frame_id, msg.child_frame_id = "aegis_world", "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, s.p_wb)
        q = msg.pose.pose.orientation
        q.w, q.x, q.y, q.z = map(float, s.q_wb)
        idx = [0, 1, 2, 6, 7, 8]
        # Rotate local angular errors to world-frame orientation coordinates.
        from aegis_vio.estimation.ekf import rotation_matrix
        R = rotation_matrix(s.q_wb)
        vb = R.T @ s.v_wb
        wb = self.last_gyro - s.b_g
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = map(float, vb)
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = map(float, wb)
        # Marginal approximation; not a calibrated twist uncertainty.
        twist_cov = np.zeros((6, 6))
        twist_cov[:3, :3] = R.T @ s.covariance[3:6, 3:6] @ R
        twist_cov[3:, 3:] = s.covariance[9:12, 9:12] + np.eye(3) * .01
        msg.twist.covariance = twist_cov.ravel().tolist()
        J = np.eye(6)
        J[3:, 3:] = rotation_matrix(s.q_wb)
        msg.pose.covariance = (J @ s.covariance[np.ix_(idx, idx)] @ J.T).ravel().tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Estimator()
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
