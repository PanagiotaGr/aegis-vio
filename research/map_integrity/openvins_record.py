"""Save real OpenVINS ROS 2 pose estimates in TUM format (no ground truth)."""
import argparse
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Recorder(Node):
    def __init__(self, path):
        super().__init__("aegis_openvins_recorder")
        self.file = path.open("w", buffering=1)
        self.last = -1
        self.count = 0
        self.create_subscription(PoseWithCovarianceStamped, "/ov_msckf/poseimu",
                                 self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        stamp = msg.header.stamp
        timestamp = stamp.sec * 10**9 + stamp.nanosec
        if timestamp <= self.last:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.file.write(f"{stamp.sec}.{stamp.nanosec:09d} {p.x:.12g} {p.y:.12g} "
                        f"{p.z:.12g} {q.x:.12g} {q.y:.12g} {q.z:.12g} {q.w:.12g}\n")
        self.last = timestamp
        self.count += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Recorder(args.output)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.file.close()
        print(f"Recorded {node.count} unique timestamped poses", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
