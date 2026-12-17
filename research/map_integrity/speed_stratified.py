"""Post-hoc real EuRoC speed-stratified selective ranking audit."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from research.map_integrity import feature_ablation as ablation
from research.map_integrity import real_health_study as health


def stratified(speed, error, scores, edges):
    speed, error, edges = map(lambda a: np.asarray(a, float), (speed, error, edges))
    if (speed.ndim != 1 or speed.shape != error.shape or not len(speed)
            or not np.isfinite(speed).all() or not np.isfinite(error).all()
            or not np.isfinite(edges).all() or np.any(np.diff(edges) <= 0)):
        raise ValueError('Invalid speed strata')
    if any(np.shape(v) != speed.shape or not np.isfinite(v).all() for v in scores.values()):
        raise ValueError('Invalid score stream')
    bins = np.searchsorted(edges, speed, side='right')
    rows = []
    for i in range(len(edges)+1):
        mask = bins == i
        if not mask.any():
            continue
        rows.append({'bin': i, 'windows': int(mask.sum()),
                     'event_rate': float(np.mean(error[mask] > .1)),
                     'scores': {k: ablation.aurc(v[mask], error[mask]) for k, v in scores.items()}})
    # Within each stratum, rank at identical fractions; aggregate using its population.
    # The 80% point uses ceil(.8*n) separately in each bin.
    weighted = {k: {m: float(sum(r['windows']*r['scores'][k][m] for r in rows)/len(speed))
                    for m in ('aurc', 'event_at_80')} for k in scores}
    return {'windows': len(speed), 'bins': rows, 'weighted': weighted}


def study(root):
    seqs = health.CAL+health.EVAL+ablation.FROZEN
    prior = ablation.study(root)  # validates original source and target revisions
    report = {'scope': 'posthoc_real_euroc_speed_stratified_ranking_not_online_policy',
              'source_quantiles': [.25, .5, .75], 'fit': health.CAL,
              'additional': ablation.FROZEN, 'exploratory': health.EVAL, 'methods': {}}
    for backend in health.METHODS:
        files = {s: root/s/f'{backend}.csv' for s in seqs}
        data = {s: health.load(p) for s,p in files.items()}
        hashes = {s: hashlib.sha256(p.read_bytes()).hexdigest() for s,p in files.items()}
        if hashes != prior['methods'][backend]['csv_sha256']:
            raise ValueError('CSV changed during analysis')
        model = health.fit([data[s] for s in health.CAL])
        speed_model = health.fit([ablation.subset(data[s], (8,)) for s in health.CAL])
        edges = np.unique([health.weighted_quantile([data[s][0][:,8] for s in health.CAL], q)
                           for q in (.25,.5,.75)])
        result = {'source_speed_edges_m_s': edges.tolist(), 'csv_sha256': hashes, 'recordings': {}}
        for s in health.EVAL+ablation.FROZEN:
            x,y,t = data[s]
            scores = {'current_risk': x[:,0], 'full': ablation.predict(data[s], model),
                      'speed_only': ablation.predict(ablation.subset(data[s], (8,)), speed_model),
                      'elapsed_only': t, 'random_expected': np.zeros(len(y))}
            i = ablation.disjoint(t)
            result['recordings'][s] = {'all': stratified(x[:,8], y, scores, edges),
                'nonoverlap': stratified(x[i,8],y[i],{k:v[i] for k,v in scores.items()},edges)}
        for label, group in (('additional_macro', ablation.FROZEN), ('combined_macro', health.EVAL+ablation.FROZEN)):
            result[label] = {sub: {k: {m: float(np.mean([result['recordings'][s][sub]['weighted'][k][m] for s in group]))
                                     for m in ('aurc','event_at_80')} for k in scores}
                             for sub in ('all','nonoverlap')}
        report['methods'][backend] = result
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(study(a.root),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
