"""Inspect real Ouster point timestamps before selecting a deskew convention."""
import argparse
import csv
import json
import subprocess
from pathlib import Path

import numpy as np

from research.map_integrity import ntu_viral_audit as audit

TOPICS = ("/os1_cloud_node1/points", "/os1_cloud_node2/points")


def point_fields(msg):
    fields = {f.name: f for f in msg.fields}
    names = ("x", "y", "z", "t", "ring")
    types = (7, 7, 7, 6, 2)
    formats = ("f4", "f4", "f4", "u4", "u1")
    endian = ">" if msg.is_bigendian else "<"
    offsets = []
    for name, datatype, fmt in zip(names, types, formats):
        f = fields[name]
        if (f.datatype != datatype or f.count != 1
                or not 0 <= f.offset <= msg.point_step-np.dtype(fmt).itemsize):
            raise ValueError(f"Unexpected point field: {name}")
        offsets.append(f.offset)
    if (msg.width <= 0 or msg.height <= 0 or msg.row_step < msg.width*msg.point_step
            or len(msg.data) != msg.row_step*msg.height):
        raise ValueError("Invalid organized cloud layout")
    dtype = np.dtype({"names": names, "formats": [endian+f for f in formats],
                      "offsets": offsets, "itemsize": msg.point_step})
    return np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))


def inspect_cloud(msg):
    a = point_fields(msg)
    valid = (np.isfinite(a["x"]) & np.isfinite(a["y"]) & np.isfinite(a["z"])
             & ((a["x"] != 0) | (a["y"] != 0) | (a["z"] != 0)))
    t = a["t"].astype(np.int64)
    v = t[valid]
    if not len(v):
        raise ValueError("No valid XYZ points")
    rings = a["ring"][valid]
    # Do not assume flattened cloud order is chronological.
    return {"points": int(a.size), "valid_xyz": int(valid.sum()),
            "raw_t_min": int(t.min()), "raw_t_max": int(t.max()),
            "valid_t_min": int(v.min()), "valid_t_max": int(v.max()),
            "valid_t_span": int(v.max()-v.min()),
            "valid_zero_t": int((v == 0).sum()),
            "distinct_valid_t": int(len(np.unique(v))),
            "distinct_valid_rings": int(len(np.unique(rings))),
            "ring_min": int(rings.min()), "ring_max": int(rings.max()),
            "row_time_decreases": int((np.diff(t, axis=1) < 0).sum()),
            "column_time_decreases": int((np.diff(t, axis=0) < 0).sum())}


def summary(rows):
    if len(rows) < 2:
        raise ValueError("Insufficient scans")
    stamps = np.array([r["timestamp_ns"] for r in rows], dtype=np.int64)
    dt = np.diff(stamps)
    if np.any(dt <= 0):
        raise ValueError("Nonmonotonic scan header times")
    spans = np.array([r["valid_t_span"] for r in rows])
    q = [0., .05, .5, .95, 1.]
    return {"scans": len(rows), "quantile_levels": q,
            "header_interval_ms": np.quantile(dt/1e6, q).tolist(),
            "raw_t_span_quantiles": np.quantile(spans, q).tolist(),
            "candidate_span_ms_if_ns": np.quantile(spans/1e6, q).tolist(),
            "candidate_span_to_previous_header_interval_ratio": np.quantile(spans[1:]/dt, q).tolist(),
            "valid_xyz_fraction": sum(r["valid_xyz"] for r in rows)/sum(r["points"] for r in rows),
            "scans_with_zero_valid_t": sum(r["valid_zero_t"] > 0 for r in rows),
            "scans_with_row_time_decreases": sum(r["row_time_decreases"] > 0 for r in rows),
            "scans_with_column_time_decreases": sum(r["column_time_decreases"] > 0 for r in rows),
            "scans_with_16_valid_rings": sum(r["distinct_valid_rings"] == 16 for r in rows)}


def run(bag):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    rows = {k: [] for k in TOPICS}
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in TOPICS]
        if {c.topic for c in connections} != set(TOPICS):
            raise ValueError("Missing LiDAR streams")
        for c, receipt, raw in reader.messages(connections=connections):
            if c.msgtype != audit.TOPICS[c.topic]:
                raise ValueError("Unexpected message type")
            msg = store.deserialize_ros1(raw, c.msgtype)
            rows[c.topic].append({"timestamp_ns": audit.stamp_ns(msg),
                                  "bag_timestamp_ns": int(receipt), **inspect_cloud(msg)})
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", required=True, type=Path)
    p.add_argument("--bag", required=True, type=Path)
    p.add_argument("--output", required=True, type=Path)
    a = p.parse_args()
    digest = audit.sha256(a.archive)
    if digest != audit.ARCHIVE_SHA256:
        raise ValueError("Archive differs from audited source")
    audit.extract_bag(a.archive, a.bag)
    bag_hash = audit.sha256(a.bag)
    if bag_hash != "1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8":
        raise ValueError("Bag differs from audited source")
    rows = run(a.bag)
    report = {"scope": "real_ntu_viral_point_time_audit_not_deskew_validation",
              "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
              "archive_sha256": digest, "bag_sha256": bag_hash,
              "timestamp_units": "raw uint32; nanosecond interpretation diagnostic only",
              "topics": {k: summary(v) for k, v in rows.items()}}
    a.output.mkdir(parents=True, exist_ok=True)
    for i, topic in enumerate(TOPICS):
        with (a.output/f"lidar_{i+1}.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[topic][0]))
            writer.writeheader()
            writer.writerows(rows[topic])
    (a.output/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
