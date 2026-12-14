"""Convert recorded EuRoC ASL stereo and IMU to ROS 2 Jazzy MCAP.

No generated sensor measurements, timestamp resampling, or GT topic.
The source YAML calibration and reference CSV are kept separate.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import heapq
import json
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import CameraInfo, Image, Imu

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.audit_euroc import audit_sequence, read_stream

TOPICS = {
    "/camera/left/image_raw": Image,
    "/camera/right/image_raw": Image,
    "/camera/left/camera_info": CameraInfo,
    "/camera/right/camera_info": CameraInfo,
    "/imu/data": Imu,
}


def header(msg, t, frame):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(t), 10**9)
    msg.header.frame_id = frame
    return msg


def camera_info(cal, t, frame):
    fx, fy, cx, cy = map(float, cal["intrinsics"])
    w, h = map(int, cal["resolution"])
    if cal["camera_model"] != "pinhole" or cal["distortion_model"] not in ("radial-tangential", "radtan"):
        raise ValueError("Unsupported raw camera calibration")
    msg = header(CameraInfo(), t, frame)
    msg.width, msg.height = w, h
    msg.distortion_model = "plumb_bob"
    msg.d = list(map(float, cal["distortion_coefficients"])) + [0.0]
    msg.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
    msg.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    msg.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]
    return msg


def camera_events(root, sensor, side, rows, lo, hi):
    cal = yaml.safe_load((root/sensor/"sensor.yaml").read_text())
    frame = f"{side}_camera_optical"
    for t, name in rows:
        t = int(t)
        if not lo <= t <= hi:
            continue
        img = cv2.imread(str(root/sensor/"data"/name), cv2.IMREAD_UNCHANGED)
        if img is None or img.dtype != np.uint8 or img.ndim != 2 or tuple(img.shape[::-1]) != tuple(cal["resolution"]):
            raise ValueError(f"Unexpected image: {sensor}/{name}")
        msg = header(Image(), t, frame)
        msg.height, msg.width = img.shape
        msg.encoding, msg.is_bigendian, msg.step = "mono8", 0, img.shape[1]
        msg.data = img.tobytes()
        yield t, f"/camera/{side}/camera_info", camera_info(cal, t, frame)
        yield t, f"/camera/{side}/image_raw", msg


def imu_events(rows, lo, hi):
    for row in rows:
        t = int(row[0])
        if not lo <= t <= hi:
            continue
        gx, gy, gz, ax, ay, az = map(float, row[1:])
        msg = header(Imu(), t, "imu_link")
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx, gy, gz
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax, ay, az
        msg.orientation_covariance[0] = -1.
        # No per-sample covariance is supplied by the source; zeros mean unknown.
        yield t, "/imu/data", msg


def digest_update(digest, timestamp, payload):
    digest.update(int(timestamp).to_bytes(8, "little"))
    digest.update(len(payload).to_bytes(8, "little"))
    digest.update(payload)


def convert(sequence, output, max_pairs=None):
    audit = audit_sequence(sequence)
    root = sequence/"mav0"
    lt, left = read_stream(root, "cam0", 2)
    rt, right = read_stream(root, "cam1", 2)
    it, imu = read_stream(root, "imu0", 7)
    pairs = np.intersect1d(lt, rt, assume_unique=True)
    pairs = pairs[(pairs >= audit["overlap_start_ns"]) & (pairs <= audit["overlap_end_ns"])]
    if max_pairs is not None:
        if max_pairs < 2:
            raise ValueError("At least two stereo pairs required")
        pairs = pairs[:max_pairs]
    lo, hi = map(int, (pairs[0], pairs[-1]))
    # Preserve all raw camera frames and IMU samples within the selected time interval.
    counts = Counter()
    hashes = {k: hashlib.sha256() for k in TOPICS}
    expected = {
        "/camera/left/image_raw": int(np.count_nonzero((lt >= lo) & (lt <= hi))),
        "/camera/right/image_raw": int(np.count_nonzero((rt >= lo) & (rt <= hi))),
        "/imu/data": int(np.count_nonzero((it >= lo) & (it <= hi))),
    }
    for side in ("left", "right"):
        expected[f"/camera/{side}/camera_info"] = expected[f"/camera/{side}/image_raw"]
    output.mkdir(parents=True, exist_ok=False)
    bag = output/"bag"
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    for name, cls in TOPICS.items():
        writer.create_topic(rosbag2_py.TopicMetadata(id=0, name=name,
                            type=f"sensor_msgs/msg/{cls.__name__}", serialization_format="cdr"))
    streams = (imu_events(imu, lo, hi), camera_events(root, "cam0", "left", left, lo, hi),
               camera_events(root, "cam1", "right", right, lo, hi))
    for t, topic, msg in heapq.merge(*streams, key=lambda event: event[0]):
        payload = serialize_message(msg)
        writer.write(topic, payload, t)
        digest_update(hashes[topic], t, payload)
        counts[topic] += 1
    del writer
    if not (bag/"metadata.yaml").is_file() or dict(counts) != expected:
        raise RuntimeError("Bag finalization or source-count mismatch")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    read_counts = Counter()
    read_hashes = {k: hashlib.sha256() for k in TOPICS}
    last = -1
    while reader.has_next():
        topic, payload, t = reader.read_next()
        if t < last:
            raise RuntimeError("Nonchronological bag data")
        last = t
        msg = deserialize_message(payload, TOPICS[topic])
        stamp = msg.header.stamp
        if stamp.sec*10**9 + stamp.nanosec != t:
            raise RuntimeError("Header/bag timestamp mismatch")
        digest_update(read_hashes[topic], t, payload)
        read_counts[topic] += 1
    if counts != read_counts or any(hashes[k].digest() != read_hashes[k].digest() for k in TOPICS):
        raise RuntimeError("MCAP round-trip mismatch")
    calibration = output/"calibration"
    calibration.mkdir()
    for sensor in ("cam0", "cam1", "imu0"):
        shutil.copyfile(root/sensor/"sensor.yaml", calibration/f"{sensor}.yaml")
    report = {"evidence": "real_euroc_ros2_mcap_roundtrip",
              "sequence": sequence.name, "start_ns": lo, "end_ns": hi,
              "exact_stereo_pairs": len(pairs), "topic_counts": dict(counts),
              "serialized_sha256_by_topic": {k: v.hexdigest() for k, v in hashes.items()},
              "ground_truth_in_bag": False, "calibration": "original ASL YAML alongside bag",
              "roundtrip_verified": True}
    (output/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-pairs", type=int)
    args = parser.parse_args()
    convert(args.sequence, args.output, args.max_pairs)


if __name__ == "__main__":
    main()
