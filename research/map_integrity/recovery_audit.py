"""Observed recovery opportunity audit on real VIO streams; no counterfactual motion."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from research.map_integrity import online_integrity as online
from research.map_integrity import real_health_study as health


def runs(mask, time, min_span=.5, max_gap=.25):
    mask, time = np.asarray(mask, bool), np.asarray(time, float)
    if (mask.ndim != 1 or mask.shape != time.shape or not len(time)
            or not np.isfinite(time).all() or np.any(np.diff(time) <= 0)
            or min_span < 0 or max_gap <= 0):
        raise ValueError('Invalid episode stream')
    start = None
    result = []
    for i, t in enumerate(time):
        if start is not None and (not mask[i] or t-time[i-1] > max_gap):
            if time[i-1]-time[start] >= min_span:
                result.append((start, i-1))
            start = None
        if mask[i] and start is None:
            start = i
    if start is not None and time[-1]-time[start] >= min_span:
        result.append((start, len(time)-1))
    return result


def audit(keep, error, time):
    keep, error, time = np.asarray(keep, bool), np.asarray(error, float), np.asarray(time, float)
    if (keep.shape != error.shape or error.shape != time.shape
            or not np.isfinite(error).all() or np.any(error < 0)):
        raise ValueError('Invalid episode inputs')
    bad = runs(error > .1, time)
    good = dict(runs(error <= .1, time))
    episodes, opportunities = [], []
    for a, b in bad:
        blocked = np.flatnonzero(~keep[a:b+1])
        reentries = int(np.count_nonzero((~keep[a:b]) & keep[a+1:b+1]))
        prior = (time >= time[a]-1.) & (time < time[a])
        episodes.append({'onset_s': float(time[a]), 'end_s': float(time[b]),
                         'blocked_at_onset': bool(not keep[a]),
                         'blocked_in_prior_second': bool((~keep[prior]).any()),
                         'any_blocked': bool(len(blocked)),
                         'first_block_delay_s': float(time[a+blocked[0]]-time[a]) if len(blocked) else None,
                         'accepted_bad_fraction': float(keep[a:b+1].mean()),
                         'reentries_during_bad': reentries})
        c = b+1
        if c in good and time[c]-time[b] <= .25:
            d = good[c]
            # Start of observed good run is retrospective; not online knowledge.
            opened = np.flatnonzero(keep[c:d+1])
            opportunities.append({'start_s': float(time[c]), 'end_s': float(time[d]),
                                  'admitted_at_start': bool(keep[c]),
                                  'any_admitted': bool(len(opened)),
                                  'first_admit_delay_s': float(time[c+opened[0]]-time[c]) if len(opened) else None,
                                  'retention': float(keep[c:d+1].mean())})
    delays = [r['first_admit_delay_s'] for r in opportunities if r['any_admitted']]
    return {'bad_episodes': len(episodes), 'blocked_at_onset': sum(r['blocked_at_onset'] for r in episodes),
            'bad_episodes_never_blocked': sum(not r['any_blocked'] for r in episodes),
            'reentries_during_bad': sum(r['reentries_during_bad'] for r in episodes),
            'observed_good_opportunities': len(opportunities),
            'opportunities_never_admitted': sum(not r['any_admitted'] for r in opportunities),
            'median_first_admit_delay_s_conditional': float(np.median(delays)) if delays else None,
            'labeled_retention': float(keep.mean()), 'episodes': episodes, 'opportunities': opportunities}


def study(root):
    ids = (online.FIT, online.CAL)+health.EVAL
    manifests = {s: json.loads((root/s/'manifest.json').read_text()) for s in ids}
    revisions = {m['revision'] for m in manifests.values()}
    if len(revisions) != 1 or any(m.get('evidence') != 'real_euroc_stereo_imu_development_replay' for m in manifests.values()):
        raise ValueError('Invalid provenance')
    report = {'scope': 'real_recorded_VIO_observed_recovery_opportunities_not_active_recovery',
              'source_revision': next(iter(revisions)), 'fit': online.FIT, 'calibration': online.CAL,
              'evaluation': health.EVAL, 'min_episode_span_s': .5, 'max_gap_s': .25, 'methods': {}}
    for backend in health.METHODS:
        files = {s: root/s/f'{backend}.csv' for s in ids}
        model = health.fit([health.load(files[online.FIT])])
        cal = health.load(files[online.CAL])
        margin = max(0., float(np.quantile(np.log1p(cal[1]/.01)-health.scores(cal, model)['causal_ridge'], .95, method='higher')))
        result = {'margin': margin, 'csv_sha256': {s: hashlib.sha256(f.read_bytes()).hexdigest() for s,f in files.items()}, 'recordings': {}}
        for s in health.EVAL:
            x, t = online.stream(files[s]); lx, y, lt = health.load(files[s])
            idx = np.searchsorted(t, lt)
            if not np.array_equal(t[idx], lt) or not np.allclose(x[idx], lx):
                raise ValueError('Causal feature mismatch')
            pred = health.scores((x, None, t), model)['causal_ridge']
            guarded = (pred+margin <= np.log(11.)) & (x[:,0] < .75) & (x[:,5] <= .25)
            policies = {'existing_risk': x[:,0] < .75, 'guarded': guarded}
            policies.update({f'dwell_{d:g}s': online.hysteresis(guarded, t, dwell=d) for d in (.1,.25,.5,1.)})
            result['recordings'][s] = {k: audit(v[idx], y, lt) for k,v in policies.items()}
        report['methods'][backend] = result
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(study(args.root), indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
