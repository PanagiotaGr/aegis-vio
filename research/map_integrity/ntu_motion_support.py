"""Header-time shadow audit of actual NTU VIRAL odometry, not accuracy or fusion."""
import argparse
import csv
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

NAMES = ('stereo_vo', 'horizontal_lidar', 'vertical_lidar')
HORIZON_NS = 1_000_000_000
AGES_NS = (100_000_000, 150_000_000, 250_000_000)


def load(z, name):
    with z.open(name+'.csv') as f:
        records = list(csv.DictReader(io.TextIOWrapper(f)))
    t = np.array([int(r['timestamp_ns']) for r in records], np.int64)
    u = np.array([int(r['updated']) for r in records], np.int64)
    p = np.array([[float(r[f'T{i}{j}']) for i in range(4) for j in range(4)]
                  for r in records]).reshape(-1, 4, 4)
    if np.any(np.diff(t) <= 0) or not np.isfinite(p).all() or not np.isin(u, [0, 1]).all():
        raise ValueError('Invalid recorded pose rows')
    if not np.allclose(p[:, 3, :], [0, 0, 0, 1], atol=1e-8):
        raise ValueError('Invalid homogeneous poses')
    return t, p, u.astype(bool)


def endpoints(t, q, age_ns):
    """Only samples at or before each endpoint; no future interpolation."""
    i = np.searchsorted(t, q-HORIZON_NS, side='right')-1
    j = np.searchsorted(t, q, side='right')-1
    lo, hi = np.maximum(i, 0), np.maximum(j, 0)
    valid = (i >= 0) & (j > i) & (q-HORIZON_NS-t[lo] <= age_ns) & (q-t[hi] <= age_ns)
    return lo, hi, valid


def audit(records):
    q = records['horizontal_lidar'][0]
    q = q[q >= max(v[0][0] for v in records.values())+HORIZON_NS]
    q = q[q <= min(v[0][-1] for v in records.values())]
    results = {}
    for age in AGES_NS:
        support, motion, endpoints_t = {}, {}, {}
        for name, (t, p, u) in records.items():
            # Report both apparent row freshness and measurement-update freshness.
            _, _, support[name+'_row'] = endpoints(t, q, age)
            t, p = t[u], p[u]
            lo, hi, valid = endpoints(t, q, age)
            support[name] = valid
            motion[name] = np.linalg.inv(p[lo]) @ p[hi]
            endpoints_t[name] = (t[lo], t[hi])
        pair = support['horizontal_lidar'] & support['vertical_lidar']
        triple = pair & support['stereo_vo']
        apparent = support['horizontal_lidar_row'] & support['vertical_lidar_row'] & support['stereo_vo_row']
        d = np.linalg.inv(motion['horizontal_lidar'][pair]) @ motion['vertical_lidar'][pair]
        v = np.linalg.norm(d[:, :3, 3], axis=1)
        theta = np.degrees(np.arccos(np.clip((np.trace(d[:, :3, :3], axis1=1, axis2=2)-1)/2, -1, 1)))
        h, l = endpoints_t['horizontal_lidar'], endpoints_t['vertical_lidar']
        skew = np.maximum(abs(h[0]-l[0]), abs(h[1]-l[1]))[pair]/1e6
        def quant(x):
            return np.quantile(x, [.5, .95, 1]).tolist() if len(x) else None
        results[str(age//1_000_000)] = {'ticks': len(q), 'row_fresh_triple': int(apparent.sum()),
            'update_fresh_triple': int(triple.sum()), 'update_fresh_by_sensor': {n:int(support[n].sum()) for n in NAMES},
            'lidar_pair_ticks': int(pair.sum()), 'lidar_relative_translation_m_p50_p95_max': quant(v),
            'lidar_relative_rotation_deg_p50_p95_max': quant(theta), 'lidar_endpoint_skew_ms_p50_p95_max': quant(skew)}
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--artifact', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    with ZipFile(a.artifact) as z:
        report = json.loads(z.read('report.json'))
        records = {n: load(z, n) for n in NAMES}
        hashes = {n: hashlib.sha256(z.read(n+'.csv')).hexdigest() for n in NAMES}
    result = {'scope':'real_ntu_header_time_shadow_support_not_accuracy', 'source_revision':report['revision'],
              'bag_sha256':report['bag_sha256'], 'pose_csv_sha256':hashes,
              'horizon_ns':HORIZON_NS, 'primary_age_ms':150, 'results':audit(records)}
    a.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
