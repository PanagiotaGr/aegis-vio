"""Reference-free delayed local-body displacement residual on native LIVO/LIO."""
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
DELAY = 150_000_000
GAP = 200_000_000
RIDGE = 1e-6
BAGS = {'eee_03': '1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8',
        'nya_02': '00c98142333fc4e77aff5cd9f2752dde69c5acb71cd40c81d3dbd2694b143452'}


def load(path, seq, mode):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        raw = z.read('trajectory.tum')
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
    return t, a[:, 1:4], Rotation.from_quat(a[:, 4:]).as_matrix()


def sample(t, p, r, q, deadline):
    j = np.searchsorted(t, q)
    hi = np.clip(j, 0, len(t)-1)
    exact = (j < len(t)) & (t[hi] == q)
    lo = np.where(exact, hi, np.maximum(hi-1, 0))
    gap = t[hi]-t[lo]
    valid = (q <= deadline) & (t[hi] <= deadline) & (exact | ((j > 0) & (j < len(t)) & (gap > 0) & (gap <= GAP)))
    w = np.clip(np.divide(q-t[lo], gap, out=np.zeros(len(q)), where=gap > 0), 0., 1.)
    delta = Rotation.from_matrix(np.swapaxes(r[lo], 1, 2)@r[hi]).as_rotvec()
    return (1-w[:, None])*p[lo]+w[:, None]*p[hi], r[lo]@Rotation.from_rotvec(delta*w[:, None]).as_matrix(), valid


def relative(t, p, r, end, deadline):
    a, ra, va = sample(t, p, r, end-NS, deadline)
    b, rb, vb = sample(t, p, r, end, deadline)
    return np.einsum('nji,nj->ni', ra, b-a), np.swapaxes(ra, 1, 2)@rb, va & vb


def residuals(livo, lio, seq):
    a,b = load(livo,seq,'livo'),load(lio,seq,'lio')
    start = max(a[0][0],b[0][0])
    end = np.arange(start+NS,min(a[0][-1],b[0][-1])-DELAY+1,NS,dtype=np.int64)
    x,rx,vx=relative(*a,end,end+DELAY)
    y,ry,vy=relative(*b,end,end+DELAY)
    valid=vx & vy
    rot=Rotation.from_matrix(np.swapaxes(rx,1,2)@ry).magnitude()
    return x-y,rot,end-start,valid


def evaluate(d,rot,mean,cov):
    x=d-mean
    score=np.einsum('ni,ij,nj->n',x,np.linalg.inv(cov+RIDGE*np.eye(3)),x)
    return {'windows':len(d),'translation_disagreement_rmse_m':float(np.sqrt(np.mean(np.sum(d*d,axis=1)))),
            'translation_disagreement_p50_p95_m':np.quantile(np.linalg.norm(d,axis=1),[.5,.95]).tolist(),
            'rotation_disagreement_p50_p95_deg':np.quantile(np.degrees(rot),[.5,.95]).tolist(),
            'score_mean':float(score.mean()),'chi2_95_covered':int(np.sum(score<=chi2.ppf(.95,3))),
            'chi2_95_coverage':float(np.mean(score<=chi2.ppf(.95,3)))}


def study(source_livo,source_lio,target_livo,target_lio):
    a,ar,at,av=residuals(source_livo,source_lio,'eee_03')
    b,br,_bt,bv=residuals(target_livo,target_lio,'nya_02')
    cal=av & (at<=60*NS)
    test=av & (at-NS>=60*NS)
    mean=a[cal].mean(0)
    cov=np.cov(a[cal],rowvar=False,ddof=1)
    return {'scope':'reference_free_header_time_body_motion_residual_not_error_bound',
            'source_scheduled':len(a),'target_scheduled':len(b),'source_supported':int(av.sum()),'target_supported':int(bv.sum()),
            'mean_m':mean.tolist(),'covariance_m2':cov.tolist(),'ridge_m2':RIDGE,
            'source_calibration':evaluate(a[cal],ar[cal],mean,cov),'source_later':evaluate(a[test],ar[test],mean,cov),
            'target':evaluate(b[bv],br[bv],mean,cov)}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source-livo','source-lio','target-livo','target-lio','output'):
        p.add_argument('--'+name,required=True,type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(study(a.source_livo,a.source_lio,a.target_livo,a.target_lio),indent=2,allow_nan=False)+'\n')


