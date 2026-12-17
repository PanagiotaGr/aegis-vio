"""Post-hoc causal threshold transfer on actual TUM-VI recordings."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from research.map_integrity import domain_adaptive as adapt
from research.map_integrity import online_integrity as online
from research.map_integrity import real_health_study as health

ROOMS = ('room1', 'room2')
SOURCE_REV = '106c5f8b21f3e0081ca7494a18067980f296b7e3'
TARGET_REV = '89bee10f4eb4201b6a0fdd3dd9f3a8808036f567'


def policies(score, time, diagnostics, initial, cap):
    """Strictly past quantiles; health guard is current, not a safety certificate."""
    rolling = adapt.rolling_threshold(score, time, initial)
    bounded = np.minimum(rolling, cap)
    guard = (diagnostics[:, 0] < .75) & (diagnostics[:, 5] <= .25)
    return {'fixed': score <= initial, 'rolling': score <= rolling,
            'capped': score <= bounded, 'guarded_rolling': (score <= rolling) & guard,
            'guarded_capped': (score <= bounded) & guard}


def study(root, original):
    manifests = {s: json.loads((root/s/'manifest.json').read_text()) for s in health.CAL+ROOMS}
    for s, m in manifests.items():
        expected = (SOURCE_REV, 'real_euroc_stereo_imu_development_replay') if s in health.CAL else (
            TARGET_REV, 'real_tum_vi_room_stereo_imu_development_replay')
        if (m['revision'], m['evidence']) != expected:
            raise ValueError('Unexpected replay provenance')
        if s in ROOMS and m != original['target_manifests'][s]:
            raise ValueError('Target manifest differs from frozen report')
    report = {'scope': 'posthoc_real_tum_vi_causal_threshold_transfer_not_safety',
              'source_revision': SOURCE_REV, 'target_revision': TARGET_REV,
              'fit': health.CAL, 'evaluation': ROOMS, 'window_s': 10., 'warmup_s': 5.,
              'target_retention': .8, 'source_cap_quantile': .95, 'methods': {}}
    for backend in health.METHODS:
        files = {s: root/s/f'{backend}.csv' for s in health.CAL+ROOMS}
        hashes = {s: hashlib.sha256(p.read_bytes()).hexdigest() for s,p in files.items()}
        prior = original['methods'][backend]
        if any(hashes[s] != prior['recordings'][s]['csv_sha256'] for s in ROOMS):
            raise ValueError('Target CSV differs from frozen report')
        cal = [health.load(files[s]) for s in health.CAL]
        model = health.fit(cal)
        for v, key in zip(model, ('mean','std','beta')):
            if not np.allclose(v, prior['model'][key], rtol=0., atol=1e-10):
                raise ValueError('Frozen source model mismatch')
        cs = [health.scores(rec, model) for rec in cal]
        result = {'csv_sha256': hashes, 'thresholds': {}, 'recordings': {}}
        for s in ROOMS:
            x,t = online.stream(files[s])
            lx,y,lt = health.load(files[s])
            i = np.searchsorted(t, lt)
            if not np.array_equal(t[i],lt) or not np.allclose(x[i],lx):
                raise ValueError('Causal feature association mismatch')
            scores = health.scores((x,None,t),model)
            rec = {'all': online.summarize(np.ones(len(y),bool), y, lt, np.ones(len(t),bool),t)}
            for k in ('current_risk','causal_ridge'):
                initial = health.weighted_quantile([v[k] for v in cs],.8)
                cap = health.weighted_quantile([v[k] for v in cs],.95)
                if not np.isclose(initial, prior['thresholds'][k], rtol=0., atol=1e-10):
                    raise ValueError('Frozen threshold mismatch')
                result['thresholds'][k] = {'initial':initial,'cap':cap}
                rec[k] = {n: online.summarize(keep[i],y,lt,keep,t)
                          for n,keep in policies(scores[k],t,x,initial,cap).items()}
                if not np.isclose(rec[k]['fixed']['retention'],
                                  prior['recordings'][s]['source_threshold'][k]['retention']):
                    raise ValueError('Fixed retention mismatch')
            result['recordings'][s] = rec
        report['methods'][backend] = result
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--original',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a = p.parse_args()
    result = study(a.root,json.loads(a.original.read_text()))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
