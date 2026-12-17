"""Source-group-aware, conditional scalar displacement integrity (research only)."""
import argparse
import csv
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

NS = 1_000_000_000
DELAY = 150_000_000
GAP = 200_000_000
CAL_SECONDS = 60
QUANTILE = .95
TOLERANCES = (.02, .05, .1, .2)
LEVER = np.array([-.293656, -.012288, -.273095])
BAG_SHA = '1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8'


def interval(disagreement, margin, tolerance):
    """Conditional on witness error <= margin; no independence assumption."""
    d, b = np.broadcast_arrays(np.asarray(disagreement, float), np.asarray(margin, float))
    if (not np.isfinite(d).all() or not np.isfinite(b).all()
            or np.any(d < 0) or np.any(b < 0) or not np.isfinite(tolerance) or tolerance < 0):
        raise ValueError('Expected finite nonnegative inputs')
    lo, hi = np.maximum(0., d-b), d+b
    return lo, hi, np.where(hi <= tolerance, 1, np.where(lo > tolerance, -1, 0))


def crosscheck(shared, separate):
    """Require both groups for agreement; disagreement/conflict is unresolved."""
    a, b = np.broadcast_arrays(shared, separate)
    if not np.isin(a, [-1, 0, 1]).all() or not np.isin(b, [-1, 0, 1]).all():
        raise ValueError('Unknown decision')
    return np.where(a == b, a, 0)


def sample(t, p, q, deadline):
    t, q, deadline = (np.asarray(v, np.int64) for v in (t, q, deadline))
    if (t.ndim != 1 or len(t) < 2 or np.any(np.diff(t) <= 0)
            or p.shape != (len(t), 3) or not np.isfinite(p).all() or q.shape != deadline.shape):
        raise ValueError('Invalid sample support')
    j = np.searchsorted(t, q)
    hi = np.clip(j, 0, len(t)-1)
    exact = (j < len(t)) & (t[hi] == q)
    lo = np.where(exact, hi, np.maximum(hi-1, 0))
    gap = t[hi]-t[lo]
    valid = (q <= deadline) & (t[hi] <= deadline) & (exact | ((j > 0) & (j < len(t)) & (gap > 0) & (gap <= GAP)))
    w = np.divide(q-t[lo], gap, out=np.zeros(len(q)), where=gap > 0)
    w = np.clip(w, 0., 1.)
    return (1-w[:, None])*p[lo]+w[:, None]*p[hi], valid


def motion(t, p, end, deadline):
    a, va = sample(t, p, end-NS, deadline)
    b, vb = sample(t, p, end, deadline)
    return np.linalg.norm(b-a, axis=1), va & vb


def load_tum(path):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        raw, ref = z.read('trajectory.tum'), z.read('leica_reference.csv')
    digest = hashlib.sha256(raw).hexdigest()
    if report['bag_sha256'] != BAG_SHA or digest != report['trajectory_sha256']:
        raise ValueError('Unverified trajectory')
    a = np.loadtxt(io.BytesIO(raw), ndmin=2)
    if a.shape[1] != 8 or not np.isfinite(a).all() or np.any(abs(np.linalg.norm(a[:, 4:], axis=1)-1.) > 1e-3):
        raise ValueError('Invalid TUM rows')
    return (np.rint(a[:, 0]*NS).astype(np.int64), a[:, 1:4]+Rotation.from_quat(a[:, 4:]).apply(LEVER)), ref, digest


def load_vertical(path):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        raw, ref = z.read('vertical_raw.csv'), z.read('leica_reference.csv')
    if report['bag_sha256'] != BAG_SHA or report['calibration_sha256']['leica_prism.yaml'] != 'baa57f4242e5fbcbe89d987bb70afd2b48df38757ed44e343f240ba7841fde3f':
        raise ValueError('Unverified reference frame')
    rows = list(csv.DictReader(io.StringIO(raw.decode())))
    t = np.array([int(r['timestamp_ns']) for r in rows], np.int64)
    p = np.array([[float(r[f'T{i}{j}']) for i in range(4) for j in range(4)] for r in rows]).reshape(-1,4,4)
    if not np.isfinite(p).all() or not np.allclose(p[:,3,:],[0,0,0,1],atol=1e-8):
        raise ValueError('Invalid pose')
    updated = np.array([r['updated']=='1' for r in rows])
    return (t[updated], (p[:,:3,:3]@LEVER+p[:,:3,3])[updated]), ref, hashlib.sha256(raw).hexdigest()


def counts(decisions, bad):
    a, r = decisions == 1, decisions == -1
    return {'accepted':int(a.sum()), 'rejected':int(r.sum()), 'abstained':int((~a & ~r).sum()),
            'false_accept':int((a & bad).sum()), 'false_reject':int((r & ~bad).sum()),
            'conditional_bad_accepted':float(bad[a].mean()) if a.any() else None}


def study(livo, lio, vertical):
    records, hashes, refs = {}, {}, []
    for name, path, loader in [('livo',livo,load_tum),('lio',lio,load_tum),('vertical',vertical,load_vertical)]:
        records[name], ref, hashes[name] = loader(path)
        refs.append(ref)
    if any(r != refs[0] for r in refs):
        raise ValueError('Reference CSV mismatch')
    ref = np.genfromtxt(io.BytesIO(refs[0]), delimiter=',', names=True,
                        dtype=[('timestamp_ns','i8'),('x','f8'),('y','f8'),('z','f8')])
    # Grid derives from estimator time, never from truth or outcomes.
    start = max(t[0] for t,p in records.values())+NS
    end = np.arange(start, min(t[-1] for t,p in records.values())-DELAY+1, NS, dtype=np.int64)
    deadline = end+DELAY
    s, v = {}, {}
    for n,(t,p) in records.items():
        s[n],v[n] = motion(t,p,end,deadline)
    # Offline truth is used only for labels and calibration, not runtime decisions.
    truth, vr = motion(ref['timestamp_ns'],np.column_stack([ref[n] for n in ('x','y','z')]),end,deadline)
    common = vr & v['livo'] & v['lio'] & v['vertical']
    split = ref['timestamp_ns'][0]+CAL_SECONDS*NS
    cal = common & (end <= split)
    test = common & (end-NS >= split)
    if cal.sum()<30 or test.sum()<30:
        raise ValueError('Insufficient calibration or evaluation windows')
    margins = {n:float(np.quantile(abs(s[n][cal]-truth[cal]),QUANTILE,method='higher')) for n in ('lio','vertical')}
    target = abs(s['livo'][test]-truth[test])
    d = {n:abs(s['livo'][test]-s[n][test]) for n in margins}
    coverage, results = {}, {}
    for n,b in margins.items():
        lo,hi,_ = interval(d[n],b,.1)
        coverage[n] = {'witness_coverage':float(np.mean(abs(s[n][test]-truth[test])<=b)),
                       'target_interval_coverage':float(np.mean((lo<=target)&(target<=hi)))}
    for tol in TOLERANCES:
        a = interval(d['lio'],margins['lio'],tol)[2]
        b = interval(d['vertical'],margins['vertical'],tol)[2]
        bad = target>tol
        results[str(tol)] = {'bad_windows':int(bad.sum()),'shared_naive':counts(np.where(d['lio']<=tol,1,-1),bad),
                            'shared_margin':counts(a,bad),'separate_margin':counts(b,bad),'both_groups':counts(crosscheck(a,b),bad)}
    return {'scope':'real_ntu_development_scalar_displacement_monitor_not_position_protection_level','bag_sha256':BAG_SHA,
            'trajectory_sha256':hashes,'reference_sha256':hashlib.sha256(refs[0]).hexdigest(),
            'grid_windows':len(end),'supported_windows':int(common.sum()),'calibration_windows':int(cal.sum()),'evaluation_windows':int(test.sum()),
            'calibration_end_ns':int(split),'margins_m':margins,'coverage':coverage,'results':results}


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for n in ('livo','lio','vertical','output'):
        p.add_argument('--'+n,required=True,type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(study(a.livo,a.lio,a.vertical),indent=2,allow_nan=False)+'\n')
