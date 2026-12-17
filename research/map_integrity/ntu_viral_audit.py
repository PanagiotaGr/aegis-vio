"""Audit original NTU VIRAL ROS1 sensor recordings, without estimating poses."""
import argparse
import hashlib
import json
import shutil
import stat
from importlib.metadata import version
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

import numpy as np

MIRROR_REVISION = "4a1b869551e7baff1eb6157a61c2f5c3e3d5ffbd"
ARCHIVE_SHA256 = "c842b269cbc9c31788b22095d49e49814499769ef22df9a0728c9e7f2a0f8b94"
SEQUENCE = "eee_03"
TOPICS = {
    "/left/image_raw": "sensor_msgs/msg/Image",
    "/right/image_raw": "sensor_msgs/msg/Image",
    "/imu/imu": "sensor_msgs/msg/Imu",
    "/os1_cloud_node1/points": "sensor_msgs/msg/PointCloud2",
    "/os1_cloud_node2/points": "sensor_msgs/msg/PointCloud2",
    "/os1_cloud_node1/imu": "sensor_msgs/msg/Imu",
    "/os1_cloud_node2/imu": "sensor_msgs/msg/Imu",
    "/leica/pose/relative": "geometry_msgs/msg/PoseStamped",
}


def sha256(path):
    with path.open("rb") as f:
        h = hashlib.sha256()
        for block in iter(lambda: f.read(8 * 1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def extract_bag(archive, target):
    """Extract only one regular bag; do not extract arbitrary archive paths."""
    with ZipFile(archive) as z:
        bags = []
        inventory = []
        for m in z.infolist():
            name = PurePosixPath(m.filename)
            if name.is_absolute() or ".." in name.parts:
                raise ValueError("Unsafe ZIP path")
            if stat.S_ISLNK(m.external_attr >> 16):
                raise ValueError("ZIP symlink")
            if not m.is_dir():
                inventory.append({"name": m.filename, "bytes": m.file_size,
                                  "crc32": f"{m.CRC:08x}"})
                if name.suffix == ".bag":
                    bags.append(m)
        if len(bags) != 1 or not 0 < bags[0].file_size <= 15_000_000_000:
            raise ValueError("Expected one bounded ROS1 bag")
        target.parent.mkdir(parents=True, exist_ok=True)
        with z.open(bags[0]) as source, target.open("xb") as out:
            shutil.copyfileobj(source, out, length=8 * 1024 * 1024)
    return inventory


def stereo_pairs(left, right, tolerance_ns=3_000_000):
    """Chronological one-to-one pairing within a fixed symmetric tolerance."""
    left, right = np.asarray(left, dtype=np.int64), np.asarray(right, dtype=np.int64)
    if (left.ndim != 1 or right.ndim != 1 or tolerance_ns < 0
            or np.any(np.diff(left) <= 0) or np.any(np.diff(right) <= 0)):
        raise ValueError("Expected strictly increasing timestamps")
    i = j = 0
    pairs = []
    while i < len(left) and j < len(right):
        delta = int(left[i]) - int(right[j])
        if abs(delta) <= tolerance_ns:
            pairs.append((i, j, delta))
            i += 1
            j += 1
        elif delta < 0:
            i += 1
        else:
            j += 1
    return pairs


def stamp_ns(msg):
    s = msg.header.stamp
    if not 0 <= s.nanosec < 1_000_000_000 or s.sec < 0:
        raise ValueError("Invalid ROS header timestamp")
    return int(s.sec) * 1_000_000_000 + int(s.nanosec)


def stats(stamps, bag_times):
    x = np.asarray(stamps, dtype=np.int64)
    y = np.asarray(bag_times, dtype=np.int64)
    if len(x) < 2:
        raise ValueError("Insufficient recorded messages")
    dt = np.diff(x)
    return {"count": len(x), "first_ns": int(x[0]), "last_ns": int(x[-1]),
            "nonincreasing": int(np.sum(dt <= 0)),
            "median_positive_interval_ms": float(np.median(dt[dt > 0]) / 1e6)
            if np.any(dt > 0) else None,
            "max_positive_gap_ms": float(max(0, int(dt.max())) / 1e6),
            "bag_minus_header_ms_quantiles": np.quantile((y-x)/1e6, [0., .5, .95, 1.]).tolist()}


def describe(msg, topic):
    if topic.endswith("image_raw"):
        return {"width": int(msg.width), "height": int(msg.height),
                "encoding": str(msg.encoding), "step": int(msg.step)}
    if topic.endswith("/points"):
        fields = {f.name: {"offset": int(f.offset), "datatype": int(f.datatype),
                           "count": int(f.count)} for f in msg.fields}
        if not {"x", "y", "z", "t", "ring"}.issubset(fields):
            raise ValueError("Expected XYZ, point time and ring fields")
        return {"width": int(msg.width), "height": int(msg.height),
                "point_step": int(msg.point_step), "fields": fields}
    return {}


def audit(bag):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    stamps = {t: [] for t in TOPICS}
    times = {t: [] for t in TOPICS}
    metadata = {}
    frames = {t: set() for t in TOPICS}
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in TOPICS]
        if {c.topic for c in connections} != set(TOPICS):
            raise ValueError("Required sensor/reference topics missing")
        if any(c.msgtype != TOPICS[c.topic] for c in connections):
            raise ValueError("Unexpected ROS message type")
        all_topics = sorted({c.topic for c in reader.connections})
        for connection, timestamp, raw in reader.messages(connections=connections):
            topic = connection.topic
            msg = store.deserialize_ros1(raw, connection.msgtype)
            stamps[topic].append(stamp_ns(msg))
            times[topic].append(int(timestamp))
            frames[topic].add(msg.header.frame_id)
            if topic not in metadata:
                metadata[topic] = describe(msg, topic)
    reports = {t: {**stats(stamps[t], times[t]), "frame_ids": sorted(frames[t]),
                   "first_message": metadata[t]} for t in TOPICS}
    left, right = stamps["/left/image_raw"], stamps["/right/image_raw"]
    stereo = {"tolerance_ns": 3_000_000, "status": "not_paired_nonmonotonic"}
    if not any(reports[t]["nonincreasing"] for t in ("/left/image_raw", "/right/image_raw")):
        pairs = stereo_pairs(left, right)
        offsets = np.abs(np.asarray([p[2] for p in pairs], dtype=np.int64))
        stereo = {"status": "paired", "tolerance_ns": 3_000_000, "pairs": len(pairs),
                  "left_unmatched": len(left)-len(pairs), "right_unmatched": len(right)-len(pairs),
                  "max_abs_offset_ns": int(offsets.max()) if len(offsets) else None}
    start = max(min(stamps[t]) for t in TOPICS)
    end = min(max(stamps[t]) for t in TOPICS)
    return {"topics": reports, "all_bag_topics": all_topics, "stereo": stereo,
            "common_header_time_span_s": max(0., (end-start)*1e-9),
            "reference": "Leica prism position only; no orientation ground truth",
            "rosbags_version": version("rosbags")}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", required=True, type=Path)
    p.add_argument("--bag", required=True, type=Path)
    p.add_argument("--output", required=True, type=Path)
    a = p.parse_args()
    digest = sha256(a.archive)
    if digest != ARCHIVE_SHA256:
        raise ValueError("Pinned published archive SHA256 mismatch")
    inventory = extract_bag(a.archive, a.bag)
    report = {"scope": "real_ntu_viral_raw_sensor_audit_not_estimator_validation",
              "sequence": SEQUENCE, "mirror_revision": MIRROR_REVISION,
              "archive_sha256": digest, "bag_sha256": sha256(a.bag),
              "archive_inventory": inventory, **audit(a.bag)}
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
