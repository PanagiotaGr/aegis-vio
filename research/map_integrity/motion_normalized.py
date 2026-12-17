"""Exploratory motion-normalized error ranking on recorded EuRoC streams."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

from research.map_integrity import feature_ablation as ablation
from research.map_integrity import real_health_study as health

FLOOR_M = .5
EVENT_RATIO = .2


def normalized_labels(path):
    x, error, elapsed = health.load(path)
    d = pd.read_csv(path)
    t = d.timestamp_ns.to_numpy(dtype=np.int64)
    g = d[['gt_x', 'gt_y', 'gt_z']].to_numpy(float)
    time = (t-t[0])*1e-9
    i = np.searchsorted(time, elapsed)
    if np.any(i >= len(t)) or not np.array_equal(time[i], elapsed):
        raise ValueError('Label association mismatch')
    j = np.searchsorted(t, t[i]+1_000_000_000)
    if np.any(j >= len(t)):
        raise ValueError('Future endpoint missing')
    step = np.linalg.norm(np.diff(g, axis=0), axis=1)
    valid = np.isfinite(step) & (np.diff(t) <= 100_000_000)
    length = np.r_[0., np.cumsum(np.where(valid, step, 0.))]
    missing = np.r_[0, np.cumsum(~valid)]
    good = missing[j] == missing[i]
    if not good.any():
        raise ValueError('No fully referenced windows')
    distance = length[j[good]]-length[i[good]]
    ratio = error[good]/np.maximum(FLOOR_M, distance)
    return (x[good], ratio, elapsed[good]), distance, len(error)


def metrics(score, ratio):
    # Existing AURC helper labels >0.1; scale so threshold equals ratio >0.2.
    return ablation.aurc(score, ratio*(.1/EVENT_RATIO))


def study(root):
    prior = ablation.study(root)
    seqs = health.CAL+health.EVAL+ablation.FROZEN
    out = {'scope': 'posthoc_real_euroc_motion_normalized_error_not_fault_diagnosis',
           'distance_floor_m': FLOOR_M, 'event_ratio': EVENT_RATIO,
           'fit': health.CAL, 'exploratory': health.EVAL, 'additional': ablation.FROZEN,
           'methods': {}}
    for backend in health.METHODS:
        paths = {s: root/s/f'{backend}.csv' for s in seqs}
        hashes = {s: hashlib.sha256(p.read_bytes()).hexdigest() for s,p in paths.items()}
        if hashes != prior['methods'][backend]['csv_sha256']:
            raise ValueError('Input changed during audit')
        data = {s: normalized_labels(p) for s,p in paths.items()}
        raw = {s: health.load(paths[s]) for s in health.CAL}
        old = health.fit(list(raw.values()))
        groups = {'normalized_full': tuple(range(9)), 'normalized_no_speed': tuple(range(8)),
                  'normalized_speed_only': (8,)}
        models = {k: health.fit([ablation.subset(data[s][0], cols) for s in health.CAL])
                  for k,cols in groups.items()}
        result = {'csv_sha256': hashes, 'recordings': {}}
        for s in health.EVAL+ablation.FROZEN:
            record, distance, original = data[s]
            x,y,t = record
            scores = {k: ablation.predict(ablation.subset(record, cols), models[k])
                      for k,cols in groups.items()}
            scores.update(current_risk=x[:,0], original_predictor=ablation.predict(record, old),
                          elapsed_only=t, random_expected=np.zeros(len(y)), oracle=y)
            idx = ablation.disjoint(t)
            result['recordings'][s] = {'original_windows': original, 'valid_windows': len(y),
                'floor_fraction': float(np.mean(distance < FLOOR_M)),
                'event_prevalence': float(np.mean(y > EVENT_RATIO)),
                'all': {k: metrics(v,y) for k,v in scores.items()},
                'nonoverlap': {k: metrics(v[idx],y[idx]) for k,v in scores.items()}}
        result['additional_macro'] = {sub: {k: {m: float(np.mean([
            result['recordings'][s][sub][k][m] for s in ablation.FROZEN]))
            for m in ('aurc','event_at_80')} for k in scores} for sub in ('all','nonoverlap')}
        out['methods'][backend] = result
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(study(a.root), indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
