"""Recompute common-reference prism ATE on recorded NTU trajectories."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

from research.map_integrity.ntu_motion_support import load

NAMES = ('stereo_vo', 'horizontal_lidar', 'vertical_lidar')
PRISM = np.array([-.293656, -.012288, -.273095])
EXPECTED_PRISM_SHA = 'baa57f4242e5fbcbe89d987bb70afd2b48df38757ed44e343f240ba7841fde3f'


def interpolate(t, p, q):
    j = np.searchsorted(t, q)
    exact = (j < len(t)) & (t[np.minimum(j, len(t)-1)] == q)
    hi = np.clip(j, 1, len(t)-1)
    lo = hi-1
    gap = t[hi]-t[lo]
    valid = exact | ((j > 0) & (j < len(t)) & (gap <= 200_000_000))
    out = np.full((len(q), 3), np.nan)
    w = (q[valid]-t[lo[valid]])/gap[valid]
    out[valid] = (1-w[:, None])*p[lo[valid]]+w[:, None]*p[hi[valid]]
    out[exact] = p[j[exact]]
    return out, valid


def metrics(a, b):
    ac, bc = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a-ac).T@(b-bc))
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u@vt)
    r = u@d@vt
    e = np.linalg.norm(a@r+bc-ac@r-b, axis=1)
    return {'ate_rmse_m':float(np.sqrt(np.mean(e**2))), 'median_m':float(np.median(e)), 'max_m':float(e.max())}


def study(independent, fast, calibration):
    with ZipFile(calibration) as z:
        raw=z.read('calibration/leica_prism.yaml')
        if hashlib.sha256(raw).hexdigest()!=EXPECTED_PRISM_SHA:
            raise ValueError('Prism calibration differs from verified source')
    with ZipFile(independent) as z:
        ir=json.loads(z.read('report.json'))
        records={n:load(z,n)[:2] for n in NAMES}
    with ZipFile(fast) as z:
        fr=json.loads(z.read('report.json'))
        raw=z.read('trajectory.tum')
        if hashlib.sha256(raw).hexdigest()!=fr['trajectory_sha256']:
            raise ValueError('Trajectory checksum mismatch')
        a=np.loadtxt(io.BytesIO(raw),ndmin=2)
        t=np.rint(a[:,0]*1e9).astype(np.int64)
        p=np.repeat(np.eye(4)[None],len(a),axis=0)
        p[:,:3,:3]=Rotation.from_quat(a[:,4:]).as_matrix()
        p[:,:3,3]=a[:,1:4]
        records['fast_livo2']=(t,p)
        # Preserve 64-bit integer nanosecond stamps, not floating-point epoch times.
        ref=np.genfromtxt(io.BytesIO(z.read('leica_reference.csv')),delimiter=',',names=True,dtype=[('timestamp_ns','i8'),('x','f8'),('y','f8'),('z','f8')])
    if ir['bag_sha256']!=fr['bag_sha256'] or ir['calibration_sha256']['leica_prism.yaml']!=EXPECTED_PRISM_SHA:
        raise ValueError('Input provenance mismatch')
    q=ref['timestamp_ns']; gt=np.column_stack([ref[n] for n in ('x','y','z')])
    if np.any(np.diff(q)<=0) or not np.isfinite(gt).all():
        raise ValueError('Invalid reference')
    common=np.ones(len(q),bool); preds={}
    for name,(t,p) in records.items():
        if np.any(np.diff(t)<=0) or not np.isfinite(p).all():
            raise ValueError('Invalid trajectory')
        preds[name],valid=interpolate(t,p[:,:3,:3]@PRISM+p[:,:3,3],q)
        common &= valid
    if common.sum()<30:
        raise ValueError('Insufficient common support')
    return {'bag_sha256':ir['bag_sha256'],'reference_rows':len(q),'common_rows':int(common.sum()),'span_s':float((q[common][-1]-q[common][0])*1e-9),'metrics':{n:metrics(p[common],gt[common]) for n,p in preds.items()}}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('independent','fast','calibration','output'):
        p.add_argument('--'+name,required=True,type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(study(a.independent,a.fast,a.calibration),indent=2,allow_nan=False)+'\n')
