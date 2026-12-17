"""Causal shadow-policy evaluation; no commands or map updates are executed."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

from research.map_integrity import real_health_study as health

FIT = 'V1_01_easy'
CAL = 'V1_02_medium'
ADDITIONAL = ('MH_02_easy', 'MH_03_medium', 'MH_05_difficult')


def stream(path):
    """All causal features, including frames without future reference labels."""
    d = pd.read_csv(path)
    t = d.timestamp_ns.to_numpy(dtype=np.int64)
    if len(t) < 30 or np.any(np.diff(t) <= 0):
        raise ValueError('Invalid chronology')
    p = d[['est_x', 'est_y', 'est_z']].to_numpy(float)
    risk, quality = d.risk.to_numpy(float), d.quality.to_numpy(float)
    n, f = d.nis_per_dof.to_numpy(float), d.pixel_features.to_numpy(float)
    if not all(np.isfinite(a).all() for a in (p, risk, quality, f)):
        raise ValueError('Invalid causal diagnostics')
    elapsed = (t-t[0])*1e-9
    updated = d.updated.astype(str).str.lower().map({'true': True, 'false': False})
    if updated.isna().any():
        raise ValueError('Invalid update flag')
    age = np.empty(len(t))
    last = t[0]
    for i, flag in enumerate(updated):
        if flag:
            last = t[i]
        age[i] = (t[i]-last)*1e-9
    speed = np.r_[0., np.linalg.norm(np.diff(p, axis=0), axis=1)/(np.diff(t)*1e-9)]
    x = np.column_stack([risk, 1-quality, np.log1p(np.where(np.isfinite(n), np.maximum(n, 0), 0)),
                         ~np.isfinite(n), 1/(1+np.maximum(f, 0)), age,
                         pd.Series(risk).rolling(20, min_periods=1).max(),
                         pd.Series(1-quality).rolling(20, min_periods=1).mean(), speed])
    return x, elapsed


def hysteresis(eligible, time, dwell=.5):
    """Reject immediately; accept only after continuous eligible observations."""
    eligible, time = np.asarray(eligible, bool), np.asarray(time, float)
    if (eligible.shape != time.shape or time.ndim != 1 or not len(time)
            or not np.isfinite(time).all() or np.any(np.diff(time) <= 0)
            or not np.isfinite(dwell) or dwell < 0):
        raise ValueError('Invalid eligibility stream')
    accepted = np.zeros(len(time), bool)
    start = None
    for i, t in enumerate(time):
        if not eligible[i] or (i and t-time[i-1] > .25):
            start = None
        if eligible[i]:
            if start is None:
                start = t
            accepted[i] = t-start >= dwell
    return accepted


def summarize(keep, error, time, all_keep, all_time):
    event = error > .1
    bad = int(event.sum())
    good = int((~event).sum())
    duration = 0.
    start = None
    for k, t in zip(all_keep, all_time):
        if not k:
            start = t if start is None else start
            duration = max(duration, t-start)
        else:
            start = None
    return {'labeled': len(error), 'retention': float(keep.mean()),
            'retained_event_rate': float(event[keep].mean()) if keep.any() else None,
            'accepted_bad_fraction': float(keep[event].mean()) if bad else None,
            'rejected_good_fraction': float((~keep[~event]).mean()) if good else None,
            'event_prevalence': float(event.mean()),
            'full_stream_retention': float(all_keep.mean()),
            'transitions': int(np.count_nonzero(np.diff(all_keep))),
            'longest_rejected_span_s': float(duration)}


def study(root, evaluation):
    ids = (FIT, CAL)+tuple(evaluation)
    if len(set(ids)) != len(ids):
        raise ValueError('Overlapping recordings')
    manifests = {s: json.loads((root/s/'manifest.json').read_text()) for s in ids}
    revisions = {m['revision'] for m in manifests.values()}
    if len(revisions) != 1 or any(m.get('evidence') != 'real_euroc_stereo_imu_development_replay'
                                 for m in manifests.values()):
        raise ValueError('Invalid provenance')
    out = {'scope': 'offline causal shadow policy, not closed-loop navigation or safety',
           'fit': FIT, 'calibration': CAL, 'evaluation': evaluation,
           'source_revision': next(iter(revisions)), 'methods': {}}
    for backend in health.METHODS:
        files = {s: root/s/f'{backend}.csv' for s in ids}
        fit, cal = health.load(files[FIT]), health.load(files[CAL])
        model = health.fit([fit])
        score = health.scores(cal, model)['causal_ridge']
        residual = np.log1p(cal[1]/.01)-score
        # Descriptive one-sided residual quantile, not a conformal guarantee.
        margin = max(0., float(np.quantile(residual, .95, method='higher')))
        risk_cut = float(np.quantile(cal[0][:, 0], .8))
        ridge_cut = float(np.quantile(score, .8))
        result = {'residual_margin_log': margin, 'risk_cut': risk_cut, 'ridge_cut': ridge_cut,
                  'recordings': {}, 'csv_sha256': {s: hashlib.sha256(f.read_bytes()).hexdigest()
                                                  for s, f in files.items()}}
        for s in evaluation:
            x, t = stream(files[s])
            lx, y, lt = health.load(files[s])
            idx = np.searchsorted(t, lt)
            if not np.array_equal(t[idx], lt) or not np.allclose(x[idx], lx):
                raise ValueError('Causal feature mismatch')
            pred = health.scores((x, None, t), model)['causal_ridge']
            # log1p(.1/.01) = log(11). No target labels in any decision.
            guarded = (pred+margin <= np.log(11.)) & (x[:, 0] < .75) & (x[:, 5] <= .25)
            policies = {'all': np.ones(len(t), bool), 'existing_risk': x[:, 0] < .75,
                        'source_risk80': x[:, 0] <= risk_cut, 'source_ridge80': pred <= ridge_cut,
                        'residual_bound': pred+margin <= np.log(11.), 'guarded': guarded,
                        'guarded_hysteresis': hysteresis(guarded, t)}
            result['recordings'][s] = {k: summarize(v[idx], y, lt, v, t) for k, v in policies.items()}
        out['methods'][backend] = result
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--additional', action='store_true')
    args = p.parse_args()
    result = study(args.root, ADDITIONAL if args.additional else health.EVAL)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
