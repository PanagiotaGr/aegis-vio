"""Delayed common-time motion comparison on recorded trajectories, not integrity bounds."""
import argparse
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation

from research.map_integrity.ntu_motion_support import load

HORIZON = 1_000_000_000
DELAY = 150_000_000
MAX_GAP = 200_000_000
NAMES = ('horizontal_lidar', 'vertical_lidar')


def sample(t, poses, query, decision):
    """Interpolate only when both bracket samples precede the decision time."""
    t, query, decision = (np.asarray(x, dtype=np.int64) for x in (t, query, decision))
    if len(t) < 2 or np.any(np.diff(t) <= 0) or query.shape != decision.shape:
        raise ValueError('Invalid interpolation support')
    j = np.searchsorted(t, query, side='left')
    hi = np.clip(j, 0, len(t)-1)
    exact = (j < len(t)) & (t[hi] == query)
    lo = np.where(exact, hi, np.maximum(hi-1, 0))
    gap = t[hi]-t[lo]
    valid = (query <= decision) & (t[hi] <= decision) & (exact | ((j > 0) & (j < len(t)) & (gap > 0) & (gap <= MAX_GAP)))
    w = np.divide(query-t[lo], gap, out=np.zeros(len(query)), where=gap > 0)
    w = np.clip(w, 0., 1.)
    out = np.repeat(np.eye(4)[None], len(query), axis=0)
    a, b = poses[lo], poses[hi]
    delta = Rotation.from_matrix(np.swapaxes(a[:, :3, :3], 1, 2) @ b[:, :3, :3]).as_rotvec()
    out[:, :3, :3] = a[:, :3, :3] @ Rotation.from_rotvec(delta*w[:, None]).as_matrix()
    out[:, :3, 3] = (1-w[:, None])*a[:, :3, 3]+w[:, None]*b[:, :3, 3]
    return out, valid, lo


def disagreement(a, b):
    d = np.linalg.inv(a) @ b
    return {'translation_m_p50_p95_max': np.quantile(np.linalg.norm(d[:, :3, 3], axis=1), [.5,.95,1]).tolist(),
            'rotation_deg_p50_p95_max': np.quantile(np.degrees(Rotation.from_matrix(d[:, :3, :3]).magnitude()), [.5,.95,1]).tolist()}


def study(records):
    q = records[NAMES[0]][0]
    q = q[(q >= max(r[0][0] for r in records.values())+HORIZON+DELAY) & (q <= min(r[0][-1] for r in records.values()))]
    target = q-DELAY
    valid = np.ones(len(q), bool)
    interpolated, held = {}, {}
    for name in NAMES:
        t, p, u = records[name]
        t, p = t[u], p[u]
        a, va, i = sample(t,p,target-HORIZON,q)
        b, vb, j = sample(t,p,target,q)
        valid &= va & vb & (j > i) & (target-HORIZON-t[i] <= DELAY) & (target-t[j] <= DELAY)
        interpolated[name] = np.linalg.inv(a) @ b
        held[name] = np.linalg.inv(p[i]) @ p[j]
    if not valid.any():
        raise ValueError('No common support')
    return {'decision_ticks':len(q), 'matched_ticks':int(valid.sum()), 'delay_ns':DELAY,'horizon_ns':HORIZON,'max_bracket_gap_ns':MAX_GAP,
            'past_hold':disagreement(*(held[n][valid] for n in NAMES)),
            'delayed_interpolation':disagreement(*(interpolated[n][valid] for n in NAMES))}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--artifact',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    with ZipFile(a.artifact) as z:
        records={n:load(z,n) for n in NAMES}
        report=json.loads(z.read('report.json'))
    result={'scope':'real_ntu_delayed_header_time_motion_comparison_not_error','source_revision':report['revision'],'bag_sha256':report['bag_sha256'],**study(records)}
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
