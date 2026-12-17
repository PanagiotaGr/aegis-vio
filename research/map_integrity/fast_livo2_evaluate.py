"""Offline evaluation of native FAST-LIVO2 output against the Leica prism."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from research.map_integrity.ntu_viral_audit import sha256
from research.map_integrity.ntu_viral_odometry import REFERENCE, evaluate, load_cal, transform


def load_tum(path):
    a = np.loadtxt(path, ndmin=2)
    if a.shape[1] != 8 or len(a) < 30 or not np.isfinite(a).all():
        raise ValueError('Expected finite timestamp/position/xyzw trajectory')
    stamps = np.rint(a[:, 0]*1e9).astype(np.int64)
    if np.any(np.diff(stamps) <= 0):
        raise ValueError('Non-increasing FAST-LIVO2 pose times')
    poses = []
    for t, row in zip(stamps, a):
        q = row[4:]
        norm = np.linalg.norm(q)
        if abs(norm-1.) > 1e-3:
            raise ValueError('Invalid output quaternion')
        x, y, z, w = q/norm
        pose = np.eye(4)
        pose[:3, :3] = [
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
        pose[:3, 3] = row[1:4]
        poses.append((int(t), transform(pose), True, 0))
    return poses


def main():
    import rosbag

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bag', type=Path, required=True)
    p.add_argument('--calibration', type=Path, required=True)
    p.add_argument('--trajectory', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    lever = transform(load_cal(args.calibration/'leica_prism.yaml')['T_Body_Prism'])[:3, 3]
    rows = load_tum(args.trajectory)
    ref = []
    with rosbag.Bag(str(args.bag)) as bag:
        for _, msg, _ in bag.read_messages(topics=[REFERENCE]):
            pos = msg.pose.position
            ref.append((msg.header.stamp.to_nsec(), [pos.x, pos.y, pos.z]))
    report = evaluate({'fast_livo2': rows}, ref, lever)
    report.update(scope='real_ntu_viral_fast_livo2_development_prism_evaluation',
                  bag_sha256=sha256(args.bag), trajectory_sha256=sha256(args.trajectory),
                  pose_rows=len(rows), reference_used_for_estimation=False)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    with (args.output/'leica_reference.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['timestamp_ns', 'x', 'y', 'z'])
        for t, pos in ref:
            writer.writerow([t, *pos])


if __name__ == '__main__':
    main()
