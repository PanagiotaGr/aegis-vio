"""Post-hoc common-support trajectory audit using original replay artifacts."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import pandas as pd


def associate(t, ext, tolerance=.01):
    if np.any(np.diff(t) <= 0) or np.any(np.diff(ext[:, 0]) <= 0):
        raise ValueError('Nonmonotonic timestamps')
    out = {}
    used = set()
    for i, stamp in enumerate(t):
        j = int(np.searchsorted(ext[:, 0], stamp))
        candidates = [k for k in (j-1, j) if 0 <= k < len(ext)]
        k = min(candidates, key=lambda k: abs(ext[k, 0]-stamp))
        if k not in used and abs(ext[k, 0]-stamp) <= tolerance:
            out[i] = k
            used.add(k)
    return out


def fit_rigid(a, b):
    ac, bc = a.mean(0), b.mean(0)
    u, s, vt = np.linalg.svd((a-ac).T@(b-bc))
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u@vt)
    r = u@d@vt
    return r, bc-ac@r, s


def rmse(delta):
    return float(np.sqrt(np.mean(np.sum(delta**2, axis=-1))))


def metrics(t, pos, gt):
    prefix = t-t[0] <= 5.
    if prefix.sum() < 3 or (~prefix).sum() < 3:
        raise ValueError('Insufficient alignment or evaluation support')
    r, shift, singular = fit_rigid(pos[prefix], gt[prefix])
    full_r, full_shift, _ = fit_rigid(pos, gt)
    start = np.flatnonzero(~prefix)
    end = np.searchsorted(t, t[start]+1.)
    valid = end < len(t)
    start, end = start[valid], end[valid]
    valid = t[end]-t[start] <= 1.075
    start, end = start[valid], end[valid]
    if not len(start):
        raise ValueError('No valid one-second windows')
    p, g = pos[end]-pos[start], gt[end]-gt[start]
    return {'prefix_pairs': int(prefix.sum()), 'evaluation_pairs': int((~prefix).sum()),
            'prefix_fit_singular_values': singular.tolist(),
            'full_aligned_ate_m': rmse(pos@full_r+full_shift-gt),
            'prefix_aligned_postprefix_ate_m': rmse((pos@r+shift-gt)[~prefix]),
            'one_second_windows': len(start), 'prefix_aligned_displacement_rmse_m': rmse(p@r-g),
            'displacement_magnitude_rmse_m': float(np.sqrt(np.mean((np.linalg.norm(p,axis=1)-np.linalg.norm(g,axis=1))**2)))}


def study(paths):
    source_hash = None
    csv_hashes = None
    poses, associations, provenance = {}, {}, {}
    for name, path in paths.items():
        with ZipFile(path) as z:
            acq = json.loads(z.read('acquisition.json'))
            if acq['sequence'] != 'MH_04_difficult':
                raise ValueError('Unexpected sequence')
            source = acq['archive_sha256']
            blobs = {k: z.read('aegis/'+k+'.csv') for k in ('pixel_fixed','pixel_adaptive')}
            hashes = {k: hashlib.sha256(v).hexdigest() for k,v in blobs.items()}
            if source_hash is None:
                source_hash, csv_hashes = source, hashes
                data = {k: pd.read_csv(io.BytesIO(v)) for k,v in blobs.items()}
                mask = data['pixel_fixed'][['gt_x','gt_y','gt_z']].notna().all(axis=1)
                t = data['pixel_fixed'].timestamp_ns.to_numpy()[mask]*1e-9
                gt = data['pixel_fixed'][['gt_x','gt_y','gt_z']].to_numpy()[mask]
                for k, df in data.items():
                    if not np.array_equal(df.timestamp_ns, data['pixel_fixed'].timestamp_ns):
                        raise ValueError('AEGIS timestamps differ')
                    if not np.array_equal(df[['gt_x','gt_y','gt_z']].to_numpy()[mask], gt):
                        raise ValueError('AEGIS reference differs')
            if source != source_hash or hashes != csv_hashes:
                raise ValueError('Inconsistent actual input or AEGIS outputs')
            ext = np.loadtxt(io.BytesIO(z.read('poseimu.tum')), ndmin=2)
            if ext.shape[1] != 8 or not np.isfinite(ext).all() or len(ext) < 3:
                raise ValueError('Invalid TUM trajectory')
            poses[name] = ext
            associations[name] = associate(t, ext)
            provenance[name] = {'zip_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                                'pose_rows': len(ext), 'associated': len(associations[name]),
                                'revision': json.loads(z.read('aegis/manifest.json'))['revision']}
    common = np.array(sorted(set.intersection(*(set(a) for a in associations.values()))), int)
    if len(common) < 30:
        raise ValueError('Insufficient intersection')
    tt, g = t[common], gt[common]
    result = {k: metrics(tt, df[['est_x','est_y','est_z']].to_numpy()[mask][common],g) for k,df in data.items()}
    for k,ext in poses.items():
        result[k] = metrics(tt, ext[[associations[k][i] for i in common],1:4], g)
    return {'scope':'posthoc_MH04_common_support_prefix_alignment_not_independent_validation',
            'source_archive_sha256':source_hash, 'aegis_csv_sha256':csv_hashes,
            'profiles':provenance, 'reference_pairs':len(t), 'common_pairs':len(common),
            'common_span_s':float(tt[-1]-tt[0]), 'alignment_prefix_s':5., 'methods':result}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile', action='append', required=True, help='name=artifact.zip')
    p.add_argument('--output', type=Path, required=True)
    a=p.parse_args()
    paths={k:Path(v) for k,v in (x.split('=',1) for x in a.profile)}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(study(paths),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
