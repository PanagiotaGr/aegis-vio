"""Acquire and replay the reserved real NTU VIRAL recording nya_02.

Fail closed on archive or calibration mismatch; do not silently reuse source calibration.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

import numpy as np

from research.map_integrity import ntu_viral_audit as audit
from research.map_integrity import ntu_viral_calibration as calibration
from research.map_integrity.ntu_viral_odometry import (
    REFERENCE,
    body_pose,
    evaluate,
    load_cal,
    transform,
    xyz,
)

SEQUENCE = 'nya_02'
MIRROR = 'd0277fc24c71b6cd908c12061596c335dc3426f2'
ARCHIVE_SHA = 'bda134ecbcbd89eff813742b86fdbd181bf362ccc3dbe9589e7cdc3180a29bfa'
EXPECTED_CAL = {
    'camera_left.yaml': '751a6456e73304ab1ceeb8c8251cb99ed427d5bbcb13726b22a0932634ccb356',
    'camera_right.yaml': '014e3a7eb21d5d5190000c236fb9a5f3dccaabdd8948e1c21f8ac029e51dd8ec',
    'imu_v100.yaml': '1c3dbe6fd075d4498f9ffb5b795e842feb5743cfa703e865d9c77210f21690e9',
    'leica_prism.yaml': 'baa57f4242e5fbcbe89d987bb70afd2b48df38757ed44e343f240ba7841fde3f',
    'lidar_horz.yaml': '978061776c8d22669e68d3842bbda9e1e15ed2cc22f1dc1c80d9022b621379ee',
    'lidar_vert.yaml': '1aa6bfa91f97c125bc811821f358c3913be0ef11ddac58afae9be4b8565310d3',
    'uwb_nodes.yaml': '996d5537e33e98d09bc141b366a8ff4688bdc9e74acb4994948b2fb30244dc13',
}
VERTICAL = '/os1_cloud_node2/points'

# Original per-recording bytes from the failed preparation artifact 17113927006.
TARGET_CAL = {
    'camera_left.yaml': 'a841ed54d358c4486b690af80cca355615a0a74f628041e3b2c257da2bdba9a0',
    'camera_right.yaml': '994fccd09f8c967f332c39bc950a0ec61af0d25207e189103a7283a2ccdef806',
    'imu_v100.yaml': '3707d942972a3daac7d2b671f335ab0a310d9e1c4f8c872f9f02b7f71bb374b5',
    'leica_prism.yaml': '78f1941faae598e9907dbb2a3d4ac2d592af2580307b5cdf01e918da85d8ad65',
    'lidar_horz.yaml': 'fe00cf92aba9bef132494031e3216a2d6d1c64b80d6303e3e9e3e9fa3b12af12',
    'lidar_vert.yaml': '0241b39d05205b8b7dc4de68bb4470d49c170c785cfeca9caa8ccbbf22fa35ae',
    'uwb_nodes.yaml': '39d68bc0c6a68d4dbb9e6e3873c29c628bdecdca34d1afb0c1d34e06c88cfe56',
}


def normalized_calibration_sha(raw):
    """Allow precisely one dataset metadata line; preserve every other byte."""
    lines = raw.splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines)
               if line.rstrip(b'\r\n') == b'dataset_name: nya_02']
    if len(matches) != 1:
        raise ValueError('Expected exactly one nya_02 dataset metadata line')
    i = matches[0]
    lines[i] = lines[i].replace(b'dataset_name: nya_02', b'dataset_name: eee_03', 1)
    return hashlib.sha256(b''.join(lines)).hexdigest()



def prepare(archive, bag, output):
    if audit.sha256(archive) != ARCHIVE_SHA:
        raise ValueError('Reserved archive checksum mismatch')
    output.mkdir(parents=True, exist_ok=True)
    cal = output/'calibration'
    cal.mkdir(exist_ok=False)
    hashes, normalized, details = {}, {}, {}
    with ZipFile(archive) as z:
        for name in EXPECTED_CAL:
            members = [m for m in z.infolist()
                       if PurePosixPath(m.filename).name == name and not m.is_dir()]
            if len(members) != 1 or not 0 < members[0].file_size <= 100_000:
                raise ValueError(f'Unexpected calibration member: {name}')
            raw = z.read(members[0])
            (cal/name).write_bytes(raw)
            hashes[name] = hashlib.sha256(raw).hexdigest()
            normalized[name] = normalized_calibration_sha(raw)
            details[name] = calibration.inspect_yaml(raw)
    # Verify both original target bytes and source-equivalent normalized bytes.
    # Never modify the YAML files actually consumed by the estimators.
    different = [n for n in EXPECTED_CAL
                 if hashes[n] != TARGET_CAL[n] or normalized[n] != EXPECTED_CAL[n]]
    result = {'sequence':SEQUENCE,'mirror_revision':MIRROR,'archive_sha256':ARCHIVE_SHA,
              'calibration_sha256':hashes,'normalized_calibration_sha256':normalized,
              'calibration_details':details,
              'different_required_calibrations':different}
    (output/'prepare.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    if different:
        raise ValueError(f'Calibration differs from verified development profile: {different}')
    audit.extract_bag(archive,bag)
    result['bag_sha256'] = audit.sha256(bag)
    (output/'prepare.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


def vertical(bag, prepared, output):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    metadata = json.loads((prepared/'prepare.json').read_text())
    if (metadata['sequence'] != SEQUENCE or metadata['archive_sha256'] != ARCHIVE_SHA
            or metadata['different_required_calibrations'] or audit.sha256(bag) != metadata['bag_sha256']):
        raise ValueError('Unverified reserved bag')
    cal = prepared/'calibration'
    c = load_cal(cal/'lidar_vert.yaml')
    if c['pointcloud_topic'] != VERTICAL:
        raise ValueError('Unexpected vertical LiDAR calibration')
    ext = transform(c['T_Body_Lidar'])
    lever = transform(load_cal(cal/'leica_prism.yaml')['T_Body_Prism'])[:3,3]
    cfg = KISSConfig()
    cfg.data.deskew = False
    cfg.data.min_range, cfg.data.max_range = 2., 80.
    cfg.mapping.voxel_size = .8
    cfg.registration.max_num_threads = 1
    engine = KissICP(config=cfg)
    store = get_typestore(Stores.ROS1_NOETIC)
    ref, rows, last, initial = [], [], {}, None
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in (VERTICAL,REFERENCE)]
        if {c.topic for c in connections} != {VERTICAL,REFERENCE}:
            raise ValueError('Missing required topics')
        for c, _, raw in reader.messages(connections=connections):
            if c.msgtype != audit.TOPICS[c.topic]:
                raise ValueError('Unexpected message type')
            msg = store.deserialize_ros1(raw,c.msgtype)
            t = audit.stamp_ns(msg)
            if c.topic in last and t <= last[c.topic]:
                raise ValueError('Nonmonotonic sensor time')
            last[c.topic] = t
            if c.topic == REFERENCE:
                p = msg.pose.position
                ref.append((t,[p.x,p.y,p.z]))
                continue
            engine.register_frame(xyz(msg),np.empty(0,dtype=np.float64))
            pose = transform(np.asarray(engine.last_pose)).copy()
            if initial is None:
                initial = pose
            rows.append((t,body_pose(pose,initial,ext),True,0))
    output.mkdir(parents=True,exist_ok=True)
    with (output/'vertical_raw.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['timestamp_ns','updated','inliers']+[f'T{i}{j}' for i in range(4) for j in range(4)])
        for t,pose,updated,inliers in rows:
            writer.writerow([t,int(updated),inliers,*pose.ravel()])
    with (output/'leica_reference.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['timestamp_ns','x','y','z'])
        for t,pos in ref:
            writer.writerow([t,*pos])
    result = {'scope':'real_ntu_reserved_vertical_kiss_icp_raw','sequence':SEQUENCE,
              'bag_sha256':metadata['bag_sha256'],'archive_sha256':ARCHIVE_SHA,
              'calibration_sha256':metadata['calibration_sha256'],'pose_rows':len(rows),
              'trajectory_sha256':audit.sha256(output/'vertical_raw.csv'),
              'reference_evaluation':evaluate({'vertical_raw':rows},ref,lever)}
    (output/'report.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=('prepare','vertical'),required=True)
    p.add_argument('--archive',type=Path)
    p.add_argument('--bag',type=Path,required=True)
    p.add_argument('--prepared',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.mode=='prepare':
        prepare(a.archive,a.bag,a.output)
    else:
        vertical(a.bag,a.prepared,a.output)
