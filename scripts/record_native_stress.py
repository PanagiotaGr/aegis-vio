"""Measure native sensor stress runs without inventing motion or risk."""
import argparse
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from aegis_vio_ros.smoke import Recorder
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from aegis_vio.evaluation.odometry_comparison import compare_odometry


class StressRecorder(Recorder):
    def __init__(self):
        super().__init__()
        self.bridge = CvBridge()
        self.image_stats = []
        self.effective_counts = [0,0]
        self.high_since = None
        self.high_risk_moving = 0
        self.high_risk_checked = 0
        for i,side in enumerate(("left","right")):
            self.create_subscription(Image,f"/camera/{side}/image_raw",
                lambda m, i=i: self.measure(m,i,False), qos_profile_sensor_data)
            self.create_subscription(Image,f"/aegis/stress/{side}/image",
                lambda m, i=i: self.measure(m,i,True), qos_profile_sensor_data)

    def measure(self,msg,i,filtered):
        image = self.bridge.imgmsg_to_cv2(msg,desired_encoding="mono8")
        stamp = msg.header.stamp
        self.image_stats.append([stamp.sec*10**9+stamp.nanosec,i,int(filtered),
                                 float(image.mean()),float(cv2.Laplacian(image,cv2.CV_64F).var())])
        if filtered:
            self.effective_counts[i] += 1

    def on_risk(self,msg):
        super().on_risk(msg)
        if not np.isfinite(msg.data) or msg.data>=.75:
            if self.high_since is None:
                self.high_since = time.monotonic()
        else:
            self.high_since = None

    def on_command(self,msg):
        super().on_command(msg)
        if self.high_since is not None and time.monotonic()-self.high_since>.3:
            self.high_risk_checked += 1
            self.high_risk_moving += int(abs(msg.linear.x)>1e-4 or abs(msg.angular.z)>1e-4)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--backend",required=True)
    args,ros_args=p.parse_known_args()
    scenario=json.loads((args.output/"scenario.json").read_text())
    rclpy.init(args=ros_args)
    cv2.setNumThreads(1)
    node=StressRecorder()
    origin=None
    complete=False
    deadline=time.monotonic()+175
    try:
        while time.monotonic()<deadline and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.1)
            now=node.get_clock().now().nanoseconds
            if origin is None and min(node.counts.values())>0 and node.gt and node.est:
                origin=now
            if origin is not None and now-origin>=12_000_000_000:
                complete=True
                break
        node.pub.publish(Twist())
        for name,rows,header in (
            ("ground_truth",node.gt,["timestamp_ns","x","y","z"]),
            ("estimate",node.est,["timestamp_ns","x","y","z"]),
            ("wheel",node.wheel,["timestamp_ns","x","y","z"]),
            ("commands",node.commands,["timestamp_ns","linear_x","angular_z"]),
            ("risk",node.risks,["timestamp_ns","risk"]),
            ("dropout",node.dropout_rows,["timestamp_ns","dropout_active"]),
            ("image_metrics",node.image_stats,["timestamp_ns","camera","filtered","mean_intensity","laplacian_variance"]),
        ):
            with (args.output/(name+".csv")).open("w",newline="") as f:
                w=csv.writer(f);w.writerow(header);w.writerows(rows)
        comparison=compare_odometry(node.gt,node.est,node.wheel)
        risk=np.array([r[1] for r in node.risks],float)
        moving=sum(abs(c[1])>1e-4 or abs(c[2])>1e-4 for c in node.commands)
        capture_ok=bool(complete and min(node.counts.values())>=10 and len(node.gt)>=10
                        and len(node.est)>=10 and len(risk)>=10 and np.isfinite(risk).all()
                        and len(node.image_stats)>=20 and comparison["absolute_associations"]>=10
                        and (not scenario["blur_pixels"] or min(node.effective_counts)>=10)
                        and (not scenario["dropout"] or any(r[1] for r in node.dropout_rows)))
        report={"evidence":"native_gazebo_ros2_sensor_stress","scenario":scenario["scenario"],
                "backend":args.backend,"capture_complete":capture_ok,"sensor_messages":node.counts,
                "filtered_image_counts":node.effective_counts,"visual_updates":node.updates,
                "nonzero_commands":moving,"risk_samples":len(risk),
                "mean_risk":float(risk.mean()) if len(risk) and np.isfinite(risk).all() else None,
                "high_risk_fraction":float(np.mean(risk>=.75)) if len(risk) else None,
                "halt_during_dropout":bool(node.halt_during_dropout),
                "high_risk_command_samples_after_grace":node.high_risk_checked,
                "nonzero_commands_during_sustained_high_risk":node.high_risk_moving,
                "odometry_comparison":comparison,
                "guard_check_passed":node.high_risk_moving==0 and node.high_risk_checked>0,
                "movement_observed":moving>0,
                "notes":"Capture completeness is distinct from estimator accuracy, movement and guard performance."}
        (args.output/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        print(json.dumps(report,indent=2,allow_nan=False),flush=True)
        if not capture_ok or node.high_risk_moving:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    main()
