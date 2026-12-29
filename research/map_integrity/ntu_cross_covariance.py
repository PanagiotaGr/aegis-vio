"""Offline cross-covariance audit on real NTU native LIVO/LIO artifacts."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

NS = 1_000_000_000
LEVER = np.array([-.293656, -.012288, -.273095])
BAGS = {'eee_03': '1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8',
        'nya_02': '00c98142333fc4e77aff5cd9f2752dde69c5acb71cd40c81d3dbd2694b143452'}
RIDGE = 1e-6


def load(path, seq, mode):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        raw, ref = z.read('trajectory.tum'), z.read('leica_reference.csv')
        profile = z.read('NTU_VIRAL.yaml').decode()
    if (report['bag_sha256'] != BAGS[seq] or report['reference_used_for_estimation']
            or hashlib.sha256(raw).hexdigest() != report['trajectory_sha256']
            or f'img_en: {int(mode == "livo")}' not in profile):
        raise ValueError('Unverified input')
    a = np.loadtxt(io.BytesIO(raw), ndmin=2)
    t = np.rint(a[:, 0]*NS).astype(np.int64)
    if (a.shape[1] != 8 or not np.isfinite(a).all() or np.any(np.diff(t) <= 0)
            or np.any(abs(np.linalg.norm(a[:, 4:], axis=1)-1.) > 1e-3)):
        raise ValueError('Invalid trajectory')
    return t, a[:, 1:4]+Rotation.from_quat(a[:, 4:]).apply(LEVER), ref, report['trajectory_sha256']


def interpolate(t, p, q):
    j = np.searchsorted(t, q)
    exact = (j < len(t)) & (t[np.minimum(j, len(t)-1)] == q)
    hi = np.clip(j, 1, len(t)-1)
    lo = hi-1
    gap = t[hi]-t[lo]
    valid = exact | ((j > 0) & (j < len(t)) & (gap <= 200_000_000))
    w = np.clip((q-t[lo])/gap, 0., 1.)
    out = (1-w[:, None])*p[lo]+w[:, None]*p[hi]
    out[exact] = p[j[exact]]
    return out, valid


def rotation(a, b):
    u, s, vt = np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)))
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u@vt)
    return u@d@vt, s


def windows(livo, lio, seq):
    a, b = load(livo, seq, 'livo'), load(lio, seq, 'lio')
    if a[2] != b[2]:
        raise ValueError('Reference mismatch')
    ref = np.genfromtxt(io.BytesIO(a[2]), delimiter=',', names=True,
                        dtype=[('timestamp_ns','i8'),('x','f8'),('y','f8'),('z','f8')])
    q = ref['timestamp_ns']
    gt = np.column_stack([ref[n] for n in ('x','y','z')])
    if np.any(np.diff(q) <= 0) or not np.isfinite(gt).all():
        raise ValueError('Invalid reference')
    pa, va = interpolate(a[0], a[1], q)
    pb, vb = interpolate(b[0], b[1], q)
    common = va & vb
    prefix = common & (q <= q[0]+20*NS)
    ra, sa = rotation(pa[prefix], gt[prefix])
    rb, sb = rotation(pb[prefix], gt[prefix])
    # Separate reference rotations are offline only; not a deployable residual.
    start = np.flatnonzero(common & (q > q[0]+20*NS))
    end = np.minimum(np.searchsorted(q, q[start]+NS), len(q)-1)
    valid = common[end] & (abs(q[end]-q[start]-NS) <= 75_000_000)
    start, end = start[valid], end[valid]
    take, last = [], -1
    for k, (i,j) in enumerate(zip(start,end)):
        if q[i] >= last:
            take.append(k)
            last = q[j]
    i,j = start[take],end[take]
    truth = gt[j]-gt[i]
    e1, e2 = (pa[j]-pa[i])@ra-truth, (pb[j]-pb[i])@rb-truth
    return e1, e2, q[i]-q[0], q[j]-q[0], {'prefix_rows':int(prefix.sum()),
        'singular_values_livo':sa.tolist(),'singular_values_lio':sb.tolist(),
        'trajectory_sha256':[a[3],b[3]],'reference_sha256':hashlib.sha256(a[2]).hexdigest(),
        'common_reference_rows':int(common.sum()),'windows':len(i)}


def fit(e1, e2):
    if e1.shape != e2.shape or e1.ndim != 2 or e1.shape[1] != 3 or len(e1)< 10:
        raise ValueError('Insufficient paired vectors')
    if not np.isfinite(e1).all() or not np.isfinite(e2).all():
        raise ValueError('Nonfinite error')
    joint = np.cov(np.column_stack([e1,e2]),rowvar=False,ddof=1)
    p1,p2,c = joint[:3,:3],joint[3:,3:],joint[:3,3:]
    independent = p1+p2
    correlated = independent-c-c.T
    direct = np.cov(e1-e2,rowvar=False,ddof=1)
    if not np.allclose(correlated,direct,rtol=1e-10,atol=1e-12):
        raise ValueError('Covariance identity failed')
    return (e1-e2).mean(0), independent, correlated, c


def evaluate(e1,e2,mean,ind,corr):
    d=e1-e2-mean
    result={'windows':len(d),'livo_rmse_m':float(np.sqrt(np.mean(np.sum(e1**2,axis=1)))),
        'lio_rmse_m':float(np.sqrt(np.mean(np.sum(e2**2,axis=1)))),'disagreement_rmse_m':float(np.sqrt(np.mean(np.sum((e1-e2)**2,axis=1))))}
    for name,p in [('independent',ind),('cross_covariance',corr)]:
        score=np.einsum('ni,ij,nj->n',d,np.linalg.inv(p+RIDGE*np.eye(3)),d)
        result[name]={'mean_score':float(score.mean()),'coverage_chi2_95':float(np.mean(score<=chi2.ppf(.95,3))),
                      'covered':int(np.sum(score<=chi2.ppf(.95,3))),'score_p95':float(np.quantile(score,.95))}
    return result


def study(source_livo,source_lio,target_livo,target_lio):
    a,b,start,end,source=windows(source_livo,source_lio,'eee_03')
    c,d,_,_,target=windows(target_livo,target_lio,'nya_02')
    cal=end<=60*NS
    test=start>=60*NS
    mean,ind,corr,cross=fit(a[cal],b[cal])
    return {'scope':'offline_reference_aligned_vector_covariance_audit_not_online_integrity',
        'source':source,'target':target,'calibration_windows':int(cal.sum()),'ridge_m2':RIDGE,
        'residual_mean_m':mean.tolist(),'cross_covariance_m2':cross.tolist(),
        'independent_covariance_m2':ind.tolist(),'correlated_covariance_m2':corr.tolist(),
        'trace_ratio_correlated_to_independent':float(np.trace(corr)/np.trace(ind)),
        'source_calibration':evaluate(a[cal],b[cal],mean,ind,corr),
        'source_later':evaluate(a[test],b[test],mean,ind,corr),
        'target_all_after_prefix':evaluate(c,d,mean,ind,corr)}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source-livo','source-lio','target-livo','target-lio','output'):
        p.add_argument('--'+name,required=True,type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(study(a.source_livo,a.source_lio,a.target_livo,a.target_lio),indent=2,allow_nan=False)+'\n')
