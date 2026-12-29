"""Native ROS2 DDS replay of recorded EuRoC measurements; no GT subscription."""
from __future__ import annotations

import argparse
import csv
import json
import time
from collections import Counter, deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Float64

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise, rotation_matrix
from aegis_vio.estimation.structureless_inertial import StructurelessInertial
from aegis_vio.frontend.stereo_vo import StereoVO


def stamp(msg):
    s = msg.header.stamp
    return s.sec*10**9+s.nanosec


def camera(path):
    cal = yaml.safe_load(path.read_text())
    fx, fy, cx, cy = cal["intrinsics"]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], float)
    if cal["camera_model"] != "pinhole" or cal["distortion_model"] not in ("radial-tangential", "radtan"):
        raise ValueError("Unsupported camera calibration")
    return K, np.array(cal["distortion_coefficients"], float), np.array(cal["T_BS"]["data"], float).reshape(4,4), tuple(cal["resolution"])


class Replay(Node):
    def __init__(self, config, calibration, adaptive):
        super().__init__("euroc_calibrated_replay")
        self.config = config
        self.t0 = config["initial_timestamp_ns"]
        self.expected = config["expected_counts"]
        self.counts = Counter()
        self.latest = {}
        self.imu = deque()
        self.images = [deque(), deque()]
        self.rows = []
        self.initialized = False
        state = VIOState(p_wb=config["position"], q_wb=config["quaternion_wxyz"], v_wb=config["velocity"])
        T = np.eye(4)
        T[:3,:3], T[:3,3] = rotation_matrix(state.q_wb), state.p_wb
        K0,D0,T0,size = camera(calibration/"cam0.yaml")
        K1,D1,T1,size1 = camera(calibration/"cam1.yaml")
        if size != size1:
            raise ValueError("Stereo resolution mismatch")
        cal = yaml.safe_load((calibration/"imu0.yaml").read_text())
        if not np.allclose(np.array(cal["T_BS"]["data"]).reshape(4,4), np.eye(4), atol=1e-6):
            raise ValueError("Expected EuRoC IMU/body identity")
        noise = IMUNoise(gyro=float(cal["gyroscope_noise_density"]),
                         accel=float(cal["accelerometer_noise_density"]),
                         gyro_bias=float(cal["gyroscope_random_walk"]),
                         accel_bias=float(cal["accelerometer_random_walk"]))
        self.engine = StructurelessInertial(StereoVO(K0,D0,K1,D1,T0,T1,size,T),
                                           ErrorStateEKF(state, noise=noise), adaptive=adaptive)
        self.size = size
        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos)
        self.create_subscription(Image, "/camera/left/image_raw", lambda m: self.on_image(m,0), qos)
        self.create_subscription(Image, "/camera/right/image_raw", lambda m: self.on_image(m,1), qos)
        self.odom = self.create_publisher(Odometry, "/aegis/odom", 10)
        self.risk = self.create_publisher(Float64, "/aegis/risk", 10)

    def track(self, key, msg):
        t = stamp(msg)
        if t <= self.latest.get(key,-1):
            raise ValueError(f"Non-monotonic {key} timestamps")
        self.latest[key] = t
        self.counts[key] += 1
        if self.counts[key] > self.expected[key]:
            raise ValueError(f"Unexpected extra {key} messages")
        return t

    def on_imu(self, msg):
        t = self.track("imu",msg)
        a,w = msg.linear_acceleration,msg.angular_velocity
        self.imu.append((t,[a.x,a.y,a.z],[w.x,w.y,w.z]))
        self.drain()

    def on_image(self,msg,i):
        t = self.track(("left","right")[i],msg)
        if t >= self.t0:
            if msg.encoding != "mono8" or (msg.width,msg.height) != self.size or msg.step != msg.width:
                raise ValueError("Unexpected recorded image format")
            img = np.frombuffer(bytes(msg.data),dtype=np.uint8).reshape(msg.height,msg.width)
            self.images[i].append((t,img))
        self.drain()

    def drain(self):
        while self.images[0] and self.images[1]:
            t,left = self.images[0][0]
            tr,right = self.images[1][0]
            if t != tr:
                raise ValueError("Stereo association mismatch")
            if self.latest.get("imu",-1) < t:
                return
            self.images[0].popleft()
            self.images[1].popleft()
            if not self.initialized:
                if t != self.t0:
                    raise ValueError("Missing initial stereo frame")
                previous = None
                while self.imu and self.imu[0][0] <= t:
                    previous = self.imu.popleft()
                if previous is None:
                    raise ValueError("Missing initial IMU")
                self.engine.push_imu(t,*previous[1:])
                self.initialized = True
            while self.imu and self.imu[0][0] <= t:
                self.engine.push_imu(*self.imu.popleft())
            cv2.setRNGSeed(7)
            updated = self.engine.push_stereo(t,left,right)
            s = self.engine.ekf.state
            risk = self.engine.risk()
            self.rows.append([t,*map(float,s.p_wb),float(risk),int(updated)])
            msg = Odometry()
            msg.header.stamp.sec,msg.header.stamp.nanosec = divmod(t,10**9)
            msg.header.frame_id,msg.child_frame_id = "aegis_world","imu_link"
            msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z = map(float,s.p_wb)
            q = msg.pose.pose.orientation
            q.w,q.x,q.y,q.z = map(float,s.q_wb)
            idx = [0,1,2,6,7,8]
            J = np.eye(6)
            J[3:,3:] = rotation_matrix(s.q_wb)
            msg.pose.covariance = (J@s.covariance[np.ix_(idx,idx)]@J.T).ravel().tolist()
            self.odom.publish(msg)
            self.risk.publish(Float64(data=float(risk)))

    def done(self):
        return all(self.counts[k] == v for k,v in self.expected.items())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", type=Path, required=True)
    p.add_argument("--calibration", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--adaptive", action="store_true")
    args = p.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    cv2.setNumThreads(1)
    rclpy.init()
    node = Replay(json.loads(args.config.read_text()),args.calibration,args.adaptive)
    (args.output/"ready").touch()
    deadline = time.monotonic()+360
    error = None
    try:
        while rclpy.ok() and not node.done():
            if time.monotonic() > deadline:
                raise TimeoutError("Missing recorded messages")
            rclpy.spin_once(node,timeout_sec=.2)
        node.drain()
        if not node.done() or len(node.rows) != node.config["expected_pairs"] or any(node.images) or node.engine.visual_updates == 0:
            raise RuntimeError("Incomplete stereo processing or no visual corrections")
    except Exception as exc:  # noqa: BLE001 - serialize any replay failure in the report
        error = repr(exc)
    finally:
        with (args.output/"trajectory.csv").open("w",newline="") as f:
            w = csv.writer(f)
            w.writerow(["timestamp_ns","est_x","est_y","est_z","risk","updated"])
            w.writerows(node.rows)
        report = {"counts":dict(node.counts),"expected_counts":node.expected,
                  "processed_pairs":len(node.rows),"accepted_updates":node.engine.visual_updates,
                  "adaptive":args.adaptive,"initialization":"one GT pose and velocity at first processed stereo pair",
                  "error":error,"passed":error is None}
        (args.output/"report.json").write_text(json.dumps(report,indent=2)+"\n")
        print(json.dumps(report),flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    if error is not None:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
