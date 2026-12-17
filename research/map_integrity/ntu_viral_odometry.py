"""Development replay of real NTU VIRAL stereo VO and two LiDAR-only estimators."""
import argparse
import csv
import json
import subprocess
from collections import deque
from importlib.metadata import version
from pathlib import Path

import numpy as np
import yaml

from research.map_integrity import ntu_viral_audit as audit
from research.map_integrity import ntu_viral_calibration as calibration

CAMERA = ('/left/image_raw', '/right/image_raw')
LIDAR = ('/os1_cloud_node1/points', '/os1_cloud_node2/points')
REFERENCE = '/leica/pose/relative'
NAMES = ('stereo_vo', 'horizontal_lidar', 'vertical_lidar')


def load_cal(path):
    raw = path.read_bytes()
    if not calibration.inspect_yaml(raw)['unambiguous_top_level']:
        raise ValueError(f'Ambiguous calibration: {path.name}')
    source = '\n'.join(line for line in raw.decode('utf-8-sig').splitlines()
                       if not line.startswith('%YAML:'))
    return yaml.load(source, Loader=calibration.CalibrationLoader)


def transform(value):
    t = np.asarray(value, float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(t[:3, :3].T@t[:3, :3], np.eye(3), atol=1e-6)
            or abs(np.linalg.det(t[:3, :3])-1.) > 1e-6):
        raise ValueError('Invalid rigid transform')
    return t


def camera_parameters(c, topic):
    if (c['image_topic'] != topic or c['model_type'] != 'PINHOLE'
            or c['distortion_model'] != 'radial-tangential'
            or (c['image_width'], c['image_height']) != (752, 480)):
        raise ValueError('Unexpected camera calibration')
    p, d = c['projection_parameters'], c['distortion_parameters']
    k = np.array([[p['fx'], 0., p['cx']], [0., p['fy'], p['cy']], [0., 0., 1.]])
    return k, np.array([d[x] for x in ('k1', 'k2', 'p1', 'p2')]), transform(c['T_Body_Cam'])


def image(msg):
    if (msg.encoding != 'mono8' or (msg.width, msg.height) != (752, 480)
            or msg.step < msg.width or len(msg.data) != msg.step*msg.height):
        raise ValueError('Unexpected raw image layout')
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width].copy()


def xyz(msg):
    fields = {f.name: f for f in msg.fields}
    if not {'x', 'y', 'z'}.issubset(fields):
        raise ValueError('Missing XYZ fields')
    offsets = []
    for key in ('x', 'y', 'z'):
        f = fields[key]
        if f.datatype != 7 or f.count != 1 or not 0 <= f.offset <= msg.point_step-4:
            raise ValueError('Unexpected XYZ field')
        offsets.append(f.offset)
    if (msg.width <= 0 or msg.height <= 0 or msg.row_step < msg.width*msg.point_step
            or len(msg.data) != msg.row_step*msg.height):
        raise ValueError('Invalid point-cloud layout')
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [('>f4' if msg.is_bigendian else '<f4')]*3,
                      'offsets': offsets, 'itemsize': msg.point_step})
    a = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                   strides=(msg.row_step, msg.point_step))
    p = np.column_stack([a[k].ravel() for k in ('x', 'y', 'z')]).astype(np.float64)
    p = p[np.isfinite(p).all(axis=1) & (np.linalg.norm(p, axis=1) > 0.)]
    if len(p) < 100:
        raise ValueError('Insufficient actual LiDAR points')
    return np.ascontiguousarray(p)


def body_pose(lidar_pose, initial, t_b_l):
    return t_b_l@np.linalg.inv(initial)@lidar_pose@np.linalg.inv(t_b_l)


def prism_position(t_w_b, lever):
    return t_w_b[:3, :3]@lever+t_w_b[:3, 3]


def interpolate(t, p, query, max_gap_ns=200_000_000):
    """Interpolate positions only for offline evaluation, never extrapolate."""
    t, query = np.asarray(t, np.int64), np.asarray(query, np.int64)
    p = np.asarray(p, float)
    if len(t) < 2 or p.shape != (len(t), 3) or np.any(np.diff(t) <= 0):
        raise ValueError('Invalid trajectory support')
    j = np.searchsorted(t, query)
    exact = (j < len(t)) & (t[np.minimum(j, len(t)-1)] == query)
    hi = np.clip(j, 1, len(t)-1)
    lo = hi-1
    gap = t[hi]-t[lo]
    valid = exact | ((j > 0) & (j < len(t)) & (gap <= max_gap_ns))
    out = np.full((len(query), 3), np.nan)
    w = (query[valid]-t[lo[valid]])/gap[valid]
    out[valid] = (1-w[:, None])*p[lo[valid]]+w[:, None]*p[hi[valid]]
    out[exact] = p[j[exact]]
    return out, valid


def align(a, b):
    ac, bc = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a-ac).T@(b-bc))
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u@vt)
    r = u@d@vt
    return a@r+bc-ac@r


def evaluate(trajectories, ref, lever):
    t = np.asarray([r[0] for r in ref], np.int64)
    gt = np.asarray([r[1] for r in ref], float)
    if np.any(np.diff(t) <= 0) or not np.isfinite(gt).all():
        raise ValueError('Invalid Leica position reference')
    pred = {}
    support = np.ones(len(t), bool)
    for name, rows in trajectories.items():
        stamps = [r[0] for r in rows]
        pos = [prism_position(r[1], lever) for r in rows]
        pred[name], valid = interpolate(stamps, pos, t)
        support &= valid
    if support.sum() < 30:
        raise ValueError('Insufficient common reference support')
    out = {}
    for name, pos in pred.items():
        error = np.linalg.norm(align(pos[support], gt[support])-gt[support], axis=1)
        out[name] = {'aligned_prism_ate_rmse_m': float(np.sqrt(np.mean(error**2))),
                     'median_prism_error_m': float(np.median(error)),
                     'max_prism_error_m': float(error.max())}
    return {'reference_rows': len(t), 'common_reference_rows': int(support.sum()),
            'common_span_s': float((t[support][-1]-t[support][0])*1e-9),
            'metrics': out}


def replay(bag, cal_dir):
    import cv2
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    from aegis_vio.frontend.stereo_vo import StereoVO

    k0, d0, t0 = camera_parameters(load_cal(cal_dir/'camera_left.yaml'), CAMERA[0])
    k1, d1, t1 = camera_parameters(load_cal(cal_dir/'camera_right.yaml'), CAMERA[1])
    cv2.setNumThreads(1)
    vo = StereoVO(k0, d0, k1, d1, t0, t1, (752, 480), np.eye(4))
    lever = transform(load_cal(cal_dir/'leica_prism.yaml')['T_Body_Prism'])[:3, 3]
    lidar_transforms = {}
    engines = {}
    for topic, file in zip(LIDAR, ('lidar_horz.yaml', 'lidar_vert.yaml')):
        c = load_cal(cal_dir/file)
        if c['pointcloud_topic'] != topic:
            raise ValueError('LiDAR topic mismatch')
        lidar_transforms[topic] = transform(c['T_Body_Lidar'])
        cfg = KISSConfig()
        cfg.data.deskew = False  # No point-time/scan-end conversion validated yet.
        cfg.mapping.voxel_size = .8
        cfg.data.min_range = 2.
        cfg.data.max_range = 80.
        engines[topic] = KissICP(config=cfg)
    queue = {k: deque() for k in CAMERA}
    trajectories = {n: [] for n in NAMES}
    ref, first_lidar = [], {}
    counts = dict.fromkeys((*CAMERA, *LIDAR, REFERENCE), 0)
    last = {}
    dropped = dict.fromkeys(CAMERA, 0)
    vo_pose = np.eye(4)
    vo_initialized = False
    pairs = 0
    store = get_typestore(Stores.ROS1_NOETIC)
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in counts]
        if {c.topic for c in connections} != set(counts):
            raise ValueError('Missing required topics')
        for c, _, raw in reader.messages(connections=connections):
            topic = c.topic
            if c.msgtype != audit.TOPICS[topic]:
                raise ValueError('Unexpected message type')
            msg = store.deserialize_ros1(raw, c.msgtype)
            t = audit.stamp_ns(msg)
            if topic in last and t <= last[topic]:
                raise ValueError('Nonmonotonic sensor timestamps')
            last[topic] = t
            counts[topic] += 1
            if topic == REFERENCE:
                p = msg.pose.position
                ref.append((t, [p.x, p.y, p.z]))
            elif topic in LIDAR:
                engine = engines[topic]
                engine.register_frame(xyz(msg), np.empty(0, dtype=np.float64))
                pose = transform(np.asarray(engine.last_pose)).copy()
                if topic not in first_lidar:
                    first_lidar[topic] = pose
                body = body_pose(pose, first_lidar[topic], lidar_transforms[topic])
                trajectories[NAMES[1+LIDAR.index(topic)]].append((t, body, True, 0))
            else:
                queue[topic].append((t, image(msg)))
                if len(queue[topic]) > 50:
                    raise ValueError('Unbounded camera synchronization backlog')
                while queue[CAMERA[0]] and queue[CAMERA[1]]:
                    a, b = (queue[k][0] for k in CAMERA)
                    delta = a[0]-b[0]
                    if abs(delta) > 3_000_000:
                        k = CAMERA[0] if delta < 0 else CAMERA[1]
                        queue[k].popleft()
                        dropped[k] += 1
                        continue
                    for k in CAMERA:
                        queue[k].popleft()
                    pairs += 1
                    cv2.setRNGSeed(7)
                    estimate, diag = vo.update(a[1], b[1])
                    if estimate is not None:
                        vo_pose = transform(estimate).copy()
                    vo_initialized |= bool(diag.get('initialized', False))
                    if vo_initialized:
                        trajectories[NAMES[0]].append((a[0], vo_pose.copy(),
                                                       estimate is not None, int(diag.get('inliers', 0))))
    for k in CAMERA:
        dropped[k] += len(queue[k])
    if pairs < 30:
        raise ValueError('Insufficient actual stereo pairs')
    report = {'counts': counts, 'stereo_pairs': pairs, 'unmatched': dropped,
              'stereo_pose_rows': len(trajectories[NAMES[0]]),
              'stereo_successful_updates': sum(r[2] for r in trajectories[NAMES[0]]),
              'reference_evaluation': evaluate(trajectories, ref, lever)}
    return report, trajectories


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive', type=Path, required=True)
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    digest = audit.sha256(a.archive)
    if digest != audit.ARCHIVE_SHA256:
        raise ValueError('Archive differs from audited source')
    a.work.mkdir(parents=True, exist_ok=True)
    cal_dir = a.work/'calibration'
    cal = calibration.extract(a.archive, cal_dir)
    bag = a.work/'eee_03.bag'
    audit.extract_bag(a.archive, bag)
    report, trajectories = replay(bag, cal_dir)
    report.update(scope='real_ntu_viral_independent_sensor_odometry_development',
                  revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
                  archive_sha256=digest, bag_sha256=audit.sha256(bag),
                  calibration_sha256={k: v['sha256'] for k, v in cal.items()},
                  imu_used=False, deskew=False, timestamp_correction=False,
                  kiss_icp_version=version('kiss-icp'), rosbags_version=version('rosbags'))
    a.output.mkdir(parents=True, exist_ok=True)
    for name, rows in trajectories.items():
        with (a.output/(name+'.csv')).open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp_ns', 'updated', 'inliers']+[f'T{i}{j}' for i in range(4) for j in range(4)])
            for t, pose, updated, inliers in rows:
                writer.writerow([t, int(updated), inliers, *pose.ravel()])
    (a.output/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
