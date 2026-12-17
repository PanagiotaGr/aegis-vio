"""Reference-conditioned endpoint discrepancy intervals, not a safety guarantee."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def intervals(disagreement, margin):
    d = np.asarray(disagreement, dtype=float)
    b = np.asarray(margin, dtype=float)
    if (d.ndim != 1 or not d.size or b.shape not in ((), d.shape)
            or not np.isfinite(d).all() or not np.isfinite(b).all()
            or np.any(d < 0) or np.any(b < 0)):
        raise ValueError('Invalid discrepancy or margin')
    return np.maximum(0., d-b), d+b


def assess(disagreement, error, margin, tolerance):
    lower, upper = intervals(disagreement, margin)
    e = np.asarray(error, dtype=float)
    if (e.shape != lower.shape or not np.isfinite(e).all() or np.any(e < 0)
            or not np.isfinite(tolerance) or tolerance <= 0):
        raise ValueError('Invalid reference errors or tolerance')
    accept, reject = upper <= tolerance, lower > tolerance
    bad = e > tolerance
    return {'samples': len(e), 'interval_coverage': float(np.mean((lower <= e+1e-9) & (e <= upper+1e-9))),
            'accepted': int(accept.sum()), 'rejected': int(reject.sum()),
            'ambiguous': int((~(accept|reject)).sum()), 'bad': int(bad.sum()),
            'false_accepts': int((accept & bad).sum()), 'false_rejects': int((reject & ~bad).sum()),
            'accepted_bad_fraction': float(bad[accept].mean()) if accept.any() else None}


def study(path):
    raw = path.read_bytes()
    report = json.loads(raw)
    if report['scope'] != 'real_kitti_stereo_vo_kiss_icp_delayed_consistency_development_pilot':
        raise ValueError('Unexpected artifact scope')
    out = {'scope': 'posthoc_real_KITTI_endpoint_interval_diagnostic',
           'source_sha256': hashlib.sha256(raw).hexdigest(), 'source_revision': report['revision'],
           'records': {}}
    for drive, record in report['heldout'].items():
        rows = record['diagnostics']
        if [r['i'] for r in rows] != list(range(report['frames_per_drive'])):
            raise ValueError('Unexpected scan ordering')
        # Exclude common identity anchor, not a localization observation.
        rows = rows[1:]
        d, e, b = [np.array([r[k] for r in rows], float) for k in ('disagreement', 'error', 'lidar_error')]
        out['records'][drive] = {'max_lidar_endpoint_error_m': float(b.max()),
            'mean_lidar_endpoint_error_m': float(b.mean()),
            'max_absolute_discrepancy_error_m': float(np.max(np.abs(d-e))),
            'tolerances': {str(t): {name: assess(d,e,margin,t) for name,margin in (
                ('disagreement_only',0.), ('illustrative_margin_0.5m',.5), ('illustrative_margin_1m',1.),
                ('oracle_reference_error',b))} for t in (1.,2.,5.,10.)}}
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--artifact', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(study(a.artifact), indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
