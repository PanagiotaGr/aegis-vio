"""Compare two actual replay artifacts without changing frozen inputs."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import pandas as pd

METHODS = ('fixed', 'adaptive', 'pixel_fixed', 'pixel_adaptive')


def compare(first, second):
    with ZipFile(first) as a, ZipFile(second) as b:
        ma, mb = (json.loads(z.read('manifest.json')) for z in (a, b))
        if any(m['evidence'] != 'real_euroc_stereo_imu_development_replay' for m in (ma, mb)):
            raise ValueError('Unexpected evidence scope')
        if a.read('acquisition.json') != b.read('acquisition.json'):
            raise ValueError('Input provenance differs')
        if {k:v for k,v in ma.items() if k not in ('revision','metrics')} != {
                k:v for k,v in mb.items() if k not in ('revision','metrics')}:
            raise ValueError('Replay configuration or audit differs')
        out = {'sequence': ma['audit']['sequence'], 'revisions': [ma['revision'],mb['revision']],
               'acquisition_sha256': hashlib.sha256(a.read('acquisition.json')).hexdigest(),
               'methods': {}}
        for method in METHODS:
            raw = [z.read(method+'.csv') for z in (a,b)]
            x,y = (pd.read_csv(io.BytesIO(v)) for v in raw)
            if list(x.columns) != list(y.columns) or len(x) != len(y):
                raise ValueError('CSV structure differs')
            for k in ('timestamp_ns','time_s','gt_x','gt_y','gt_z'):
                if not x[k].equals(y[k]):
                    raise ValueError('Reference support differs')
            cols = ['est_x','est_y','est_z']
            delta = x[cols].to_numpy()-y[cols].to_numpy()
            if not np.isfinite(delta).all():
                raise ValueError('Nonfinite estimate')
            m,n = (z['metrics'][method] for z in (ma,mb))
            out['methods'][method] = {
                'rows':len(x), 'byte_identical':raw[0]==raw[1],
                'csv_sha256':[hashlib.sha256(v).hexdigest() for v in raw],
                'ate_m':[m['ate_rmse_m_unaligned'],n['ate_rmse_m_unaligned']],
                'ate_abs_difference_m':abs(m['ate_rmse_m_unaligned']-n['ate_rmse_m_unaligned']),
                'max_position_component_difference_m':float(np.abs(delta).max()),
                'max_position_norm_difference_m':float(np.linalg.norm(delta,axis=1).max()),
                'max_risk_difference':float(np.abs(x.risk-y.risk).max()),
                'changed_update_flags':int((x.updated!=y.updated).sum())}
        return out


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair',nargs=2,action='append',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    result={'scope':'real_euroc_cross_revision_replay_repeatability',
            'records':[compare(*pair) for pair in a.pair]}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
