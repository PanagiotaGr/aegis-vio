"""Post-hoc shared-error diagnostic on two native real NTU VIRAL trajectories."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

LEVER = np.array([-.293656, -.012288, -.273095])
BAG_SHA = '1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8'


def load(path):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        raw = z.read('trajectory.tum')
        if report['bag_sha256'] != BAG_SHA or hashlib.sha256(raw).hexdigest() != report['trajectory_sha256']:
            raise ValueError('Unverified input')
        ref = z.read('leica_reference.csv')
    a = np.loadtxt(io.BytesIO(raw))
    t = np.rint(a[:, 0]*1e9).astype(np.int64)
    if np.any(np.diff(t) <= 0) or not np.isfinite(a).all():
        raise ValueError('Invalid trajectory')
    return t, a[:, 1:4]+Rotation.from_quat(a[:, 4:]).apply(LEVER), ref, report['trajectory_sha256']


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


def fit_rotation(a, b):
    ac, bc = a.mean(0), b.mean(0)
    u, s, vt = np.linalg.svd((a-ac).T@(b-bc))
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u@vt)
    return u@d@vt, s


def study(livo, lio):
    t1, p1, ref1, sha1 = load(livo)
    t2, p2, ref2, sha2 = load(lio)
    if ref1 != ref2:
        raise ValueError('Different reference rows')
    ref = np.genfromtxt(io.BytesIO(ref1), delimiter=',', names=True,
                        dtype=[('timestamp_ns','i8'), ('x','f8'), ('y','f8'), ('z','f8')])
    q = ref['timestamp_ns']
    gt = np.column_stack([ref[n] for n in ('x','y','z')])
    a, va = interpolate(t1,p1,q)
    b, vb = interpolate(t2,p2,q)
    common = va & vb
    results = {}
    for seconds in (10, 20):
        prefix = common & (q <= q[0]+seconds*1_000_000_000)
        r1,s1 = fit_rotation(a[prefix],gt[prefix]); r2,s2 = fit_rotation(b[prefix],gt[prefix])
        idx = np.flatnonzero(common & (q > q[0]+seconds*1_000_000_000))
        j = np.searchsorted(q,q[idx]+1_000_000_000)
        j = np.minimum(j,len(q)-1)
        valid = common[j] & (abs(q[j]-q[idx]-1_000_000_000)<=75_000_000)
        i,j = idx[valid],j[valid]
        # Nonoverlapping windows, chosen chronologically without outcomes.
        take=[]; last=-1
        for k,(x,y) in enumerate(zip(i,j)):
            if q[x]>=last:
                take.append(k);last=q[y]
        i,j=i[take],j[take]
        e1=(a[j]-a[i])@r1-(gt[j]-gt[i]);e2=(b[j]-b[i])@r2-(gt[j]-gt[i])
        n1,n2=np.linalg.norm(e1,axis=1),np.linalg.norm(e2,axis=1)
        diff=np.linalg.norm(e1-e2,axis=1)
        results[str(seconds)]={'prefix_rows':int(prefix.sum()),'prefix_singular_values_livo':s1.tolist(),'prefix_singular_values_lio':s2.tolist(),'nonoverlap_windows':len(i),'livo_displacement_rmse_m':float(np.sqrt(np.mean(n1**2))),'lio_displacement_rmse_m':float(np.sqrt(np.mean(n2**2))),'disagreement_rmse_m':float(np.sqrt(np.mean(diff**2))),'error_norm_correlation':float(np.corrcoef(n1,n2)[0,1]),'per_axis_error_correlation':[float(np.corrcoef(e1[:,k],e2[:,k])[0,1]) for k in range(3)],'thresholds':{str(x):{'both_errors_above':int(((n1>x)&(n2>x)).sum()),'both_errors_above_disagreement_at_most':int(((n1>x)&(n2>x)&(diff<=x)).sum())} for x in (.02,.05,.1)}}
    return {'scope':'real_ntu_shared_sensor_error_diagnostic_reference_aligned_not_online_integrity','trajectory_sha256':{'livo':sha1,'lio':sha2},'reference_sha256':hashlib.sha256(ref1).hexdigest(),'bag_sha256':BAG_SHA,'common_reference_rows':int(common.sum()),'results':results}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('livo','lio','output'):
        p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();a.output.write_text(json.dumps(study(a.livo,a.lio),indent=2,allow_nan=False)+'\n')
