"""Post-hoc ablations of causal features on seven recorded EuRoC replays."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from research.map_integrity import real_health_study as health

FROZEN = ('MH_02_easy', 'MH_03_medium', 'MH_05_difficult')
GROUPS = {
    'full': tuple(range(9)),
    'risk_only': (0,),
    'without_risk': (1, 2, 3, 4, 5, 7, 8),
    'without_history': (0, 1, 2, 3, 4, 5, 8),
    'without_speed': tuple(range(8)),
    'vision_diagnostics': (1, 2, 3, 4, 5, 7),
    'speed_only': (8,),
}


def aurc(score, error):
    """Mean discrete event-risk curve with expected uniform tie breaking."""
    score, error = np.asarray(score, float), np.asarray(error, float)
    if (score.ndim != 1 or score.shape != error.shape or not len(score)
            or not np.isfinite(score).all() or not np.isfinite(error).all()):
        raise ValueError('Invalid inputs')
    order = np.argsort(score, kind='stable')
    s, e = score[order], error[order]
    starts = np.r_[0, np.flatnonzero(np.diff(s) != 0)+1]
    sizes = np.diff(np.r_[starts, len(s)])
    event = np.repeat(np.add.reduceat((e > .1).astype(float), starts)/sizes, sizes)
    curve = np.cumsum(event)/np.arange(1, len(s)+1)
    return {'aurc': float(curve.mean()), 'event_at_80': float(curve[int(np.ceil(.8*len(s)))-1]),
            'windows': len(s)}


def subset(record, columns):
    return record[0][:, columns], record[1], record[2]


def predict(record, model):
    mu, sd, beta = model
    x = record[0]
    return np.column_stack([np.ones(len(x)), (x-mu)/sd])@beta


def disjoint(time):
    idx, last = [], -np.inf
    for i, t in enumerate(time):
        if t-last >= 1.075:
            idx.append(i)
            last = t
    return np.asarray(idx, int)


def study(root):
    seqs = health.CAL+health.EVAL+FROZEN
    manifest = {s: json.loads((root/s/'manifest.json').read_text()) for s in seqs}
    revisions = {s: manifest[s]['revision'] for s in seqs}
    old = '106c5f8b21f3e0081ca7494a18067980f296b7e3'
    new = '5a244c792aaa561cb0e9a2b0de6b3af7a00320a7'
    if any(manifest[s]['evidence'] != 'real_euroc_stereo_imu_development_replay'
           or revisions[s] != (new if s in FROZEN else old) for s in seqs):
        raise ValueError('Unexpected recorded-data provenance')
    report = {'scope': 'posthoc_real_euroc_feature_ablation_not_model_selection',
              'fit': health.CAL, 'exploratory': health.EVAL, 'additional': FROZEN,
              'revisions': revisions, 'groups': {k: [health.FEATURES[i] for i in v]
                                                   for k,v in GROUPS.items()}, 'methods': {}}
    for backend in health.METHODS:
        paths = {s: root/s/f'{backend}.csv' for s in seqs}
        records = {s: health.load(p) for s,p in paths.items()}
        models = {k: health.fit([subset(records[s], cols) for s in health.CAL])
                  for k,cols in GROUPS.items()}
        result = {'csv_sha256': {s: hashlib.sha256(p.read_bytes()).hexdigest()
                                 for s,p in paths.items()}, 'recordings': {}}
        for s in health.EVAL+FROZEN:
            x, y, t = records[s]
            scores = {k: predict(subset(records[s], cols), models[k])
                      for k,cols in GROUPS.items()}
            scores.update(current_risk=x[:,0], elapsed_only=t, oracle_lower_bound=y,
                          random_expected=np.zeros(len(y)))
            i = disjoint(t)
            result['recordings'][s] = {
                'all': {k: aurc(v,y) for k,v in scores.items()},
                'nonoverlap': {k: aurc(v[i],y[i]) for k,v in scores.items()}}
        for group, seq_group in (('additional_macro', FROZEN),
                                 ('all_macro', health.EVAL+FROZEN)):
            result[group] = {}
            for sub in ('all','nonoverlap'):
                rows = [result['recordings'][s][sub] for s in seq_group]
                result[group][sub] = {k: {m: float(np.mean([r[k][m] for r in rows]))
                                           for m in ('aurc','event_at_80')} for k in rows[0]}
                gain = np.array([r['current_risk']['aurc']-r['full']['aurc'] for r in rows])
                result[group][sub]['full_gain_leave_one_recording_out'] = {
                    s: float(np.mean(np.delete(gain,i))) for i,s in enumerate(seq_group)}
        report['methods'][backend] = result
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(study(args.root), indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
