"""Frozen eee_03 scalar integrity transfer to the reserved real nya_02 recording."""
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
MARGINS = {'lio': .036964397825566514, 'vertical': 6.150159593589334}
TOLERANCES = (.02, .05, .1, .2)
LEVER = np.array([-.293656, -.012288, -.273095])
BAG_SHA = '00c98142333fc4e77aff5cd9f2752dde69c5acb71cd40c81d3dbd2694b143452'
ARCHIVE_SHA = 'bda134ecbcbd89eff813742b86fdbd181bf362ccc3dbe9589e7cdc3180a29bfa'
PRISM_SHA = '78f1941faae598e9907dbb2a3d4ac2d592af2580307b5cdf01e918da85d8ad65'


def load(path, name):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        prep = json.loads(z.read('prepared/prepare.json'))
        raw = z.read('vertical_raw.csv' if name == 'vertical' else 'trajectory.tum')
        ref = z.read('leica_reference.csv')
        prism = z.read('prepared/calibration/leica_prism.yaml')
        if (prep['sequence'] != 'nya_02' or prep['archive_sha256'] != ARCHIVE_SHA
                or prep['bag_sha256'] != BAG_SHA or report['bag_sha256'] != BAG_SHA
                or prep['different_required_calibrations']
                or hashlib.sha256(prism).hexdigest() != PRISM_SHA
                or hashlib.sha256(raw).hexdigest() != report['trajectory_sha256']):
            raise ValueError('Unverified target provenance')
        if name != 'vertical':
            mode = 'img_en: 1' if name == 'livo' else 'img_en: 0'
            if mode not in z.read('NTU_VIRAL.yaml').decode() or report['reference_used_for_estimation']:
                raise ValueError('Wrong native mode or reference input')
    if name == 'vertical':
        rows = list(csv.DictReader(io.StringIO(raw.decode())))
        t = np.array([int(r['timestamp_ns']) for r in rows], np.int64)
        pose = np.array([[float(r[f'T{i}{j}']) for i in range(4) for j in range(4)]
                         for r in rows]).reshape(-1, 4, 4)
        if not np.isfinite(pose).all() or not np.allclose(pose[:, 3, :], [0, 0, 0, 1], atol=1e-8):
            raise ValueError('Invalid pose')
        updated = np.array([r['updated'] == '1' for r in rows])
        t, p = t[updated], (pose[:, :3, :3]@LEVER+pose[:, :3, 3])[updated]
    else:
        a = np.loadtxt(io.BytesIO(raw), ndmin=2)
        if a.shape[1] != 8 or not np.isfinite(a).all() or np.any(abs(np.linalg.norm(a[:, 4:], axis=1)-1.) > 1e-3):
            raise ValueError('Invalid TUM rows')
        t = np.rint(a[:, 0]*NS).astype(np.int64)
        p = a[:, 1:4]+Rotation.from_quat(a[:, 4:]).apply(LEVER)
    if len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError('Invalid times')
    return (t, p), ref, report


def sample(t, p, q, deadline):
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


def interval(d, b, tol):
    lo, hi = np.maximum(0., d-b), d+b
    return lo, hi, np.where(hi <= tol, 1, np.where(lo > tol, -1, 0))


def counts(decisions, bad):
    a, r = decisions == 1, decisions == -1
    return {'accepted': int(a.sum()), 'rejected': int(r.sum()), 'abstained': int((~a & ~r).sum()),
            'false_accept': int((a & bad).sum()), 'false_reject': int((r & ~bad).sum()),
            'conditional_bad_accepted': float(bad[a].mean()) if a.any() else None}


def study(livo, lio, vertical):
    records, reports, refs = {}, {}, []
    for name, path in [('livo', livo), ('lio', lio), ('vertical', vertical)]:
        records[name], ref, reports[name] = load(path, name)
        refs.append(ref)
    if any(r != refs[0] for r in refs):
        raise ValueError('Reference CSV mismatch')
    ref = np.genfromtxt(io.BytesIO(refs[0]), delimiter=',', names=True,
                        dtype=[('timestamp_ns','i8'), ('x','f8'), ('y','f8'), ('z','f8')])
    if np.any(np.diff(ref['timestamp_ns']) <= 0):
        raise ValueError('Invalid reference time')
    start = max(t[0] for t,p in records.values())+NS
    end = np.arange(start, min(t[-1] for t,p in records.values())-DELAY+1, NS, dtype=np.int64)
    deadline = end+DELAY
    s, v = {}, {}
    for n,(t,p) in records.items():
        s[n],v[n] = motion(t,p,end,deadline)
    truth, vr = motion(ref['timestamp_ns'],np.column_stack([ref[n] for n in ('x','y','z')]),end,deadline)
    support = v['livo'] & v['lio'] & v['vertical']
    common = vr & support
    if not common.any():
        raise ValueError('No common support')
    target = abs(s['livo'][common]-truth[common])
    d = {n:abs(s['livo'][common]-s[n][common]) for n in MARGINS}
    coverage, results = {}, {}
    for n,b in MARGINS.items():
        lo,hi,_ = interval(d[n],b,.1)
        coverage[n] = {'witness_covered':int(np.sum(abs(s[n][common]-truth[common])<=b)),
                       'target_interval_covered':int(np.sum((lo<=target)&(target<=hi)))}
    for tol in TOLERANCES:
        a = interval(d['lio'],MARGINS['lio'],tol)[2]
        b = interval(d['vertical'],MARGINS['vertical'],tol)[2]
        bad = target>tol
        results[str(tol)] = {'bad_windows':int(bad.sum()),'shared_naive':counts(np.where(d['lio']<=tol,1,-1),bad),
                            'shared_margin':counts(a,bad),'separate_margin':counts(b,bad),'both_groups':counts(np.where(a==b,a,0),bad)}
    return {'scope':'real_ntu_nya02_frozen_scalar_displacement_transfer_not_safety', 'bag_sha256':BAG_SHA,
            'trajectory_sha256':{n:r['trajectory_sha256'] for n,r in reports.items()},
            'reference_sha256':hashlib.sha256(refs[0]).hexdigest(), 'grid_windows':len(end),
            'estimator_supported_windows':int(support.sum()), 'reference_supported_windows':int(vr.sum()),
            'common_supported_windows':int(common.sum()), 'unsupported_by_sensor':{n:int((~x).sum()) for n,x in v.items()},
            'margins_m':MARGINS, 'target_error_quantiles_m':np.quantile(target,[.5,.95,1]).tolist(),
            'coverage':coverage,'results':results,'reports':reports}


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for n in ('livo','lio','vertical','output'):
        p.add_argument('--'+n,required=True,type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(study(a.livo,a.lio,a.vertical),indent=2,allow_nan=False)+'\n')
