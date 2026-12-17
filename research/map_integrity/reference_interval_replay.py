"""Frozen source-margin test on additional actual KITTI stereo VO and LiDAR prefixes."""
import argparse
import json
import subprocess
from importlib.metadata import version
from pathlib import Path

import numpy as np

from research.map_integrity.reference_interval import assess

CAL = '0005'
EVAL = ('0009', '0011')
FRAMES = 60
TOLERANCES = (1., 2., 5., 10.)


def acquire_and_measure(drive, root):
    # Optional sensor dependencies are deliberately isolated from unit tests.
    from research.map_integrity.cross_sensor import discrepancy, lidar_poses
    from research.map_integrity.kitti_acquire import acquire
    from research.map_integrity.real_kitti import capture

    provenance = acquire(drive, root, FRAMES, allowed_drives=(CAL,)+EVAL)
    records = capture(root, drive, FRAMES, retain_geometry=True)
    poses = lidar_poses([r['raw_scan'] for r in records])
    rows = []
    for r, pose in zip(records, poses):
        d = discrepancy(r['scan'], r['pose'], pose)
        b = discrepancy(r['scan'], pose, r['truth_pose'])
        e = r['error']
        if abs(d-e) > b+1e-8:
            raise ValueError('Endpoint triangle inequality failed; audit frame convention')
        rows.append({'i': r['i'], 'disagreement_m': d, 'vo_endpoint_error_m': e,
                     'lidar_endpoint_error_m': b, 'healthy': r['healthy'],
                     'vo_position_error_m': r['position_error'],
                     'lidar_position_error_m': float(np.linalg.norm(pose[:3,3]-r['truth_pose'][:3,3]))})
    return provenance, rows


def arrays(rows):
    if [r['i'] for r in rows] != list(range(FRAMES)):
        raise ValueError('Incomplete real scan sequence')
    # Both estimates share an identity pose at initialization.
    return tuple(np.asarray([r[k] for r in rows[1:]], float) for k in (
        'disagreement_m','vo_endpoint_error_m','lidar_endpoint_error_m'))


def run(root):
    source, cal_rows = acquire_and_measure(CAL, root)
    _, _, bcal = arrays(cal_rows)
    margin = float(np.quantile(bcal, .95, method='higher'))
    out = {'scope': 'real_KITTI_reference_conditioned_stereo_VO_LiDAR_development_transfer',
           'revision': subprocess.check_output(['git','rev-parse','HEAD'], text=True).strip(),
           'kiss_icp_version': version('kiss-icp'), 'calibration_drive': CAL,
           'evaluation_drives': EVAL, 'frames_per_drive': FRAMES, 'primary_tolerance_m': 5.,
           'reference_margin_quantile': .95, 'reference_margin_m': margin,
           'calibration': {'provenance': source, 'diagnostics': cal_rows}, 'evaluation': {}}
    for drive in EVAL:
        provenance, rows = acquire_and_measure(drive, root)
        d,e,b = arrays(rows)
        out['evaluation'][drive] = {'provenance': provenance, 'diagnostics': rows,
            'reference_error_coverage': float(np.mean(b <= margin)),
            'max_reference_error_m': float(b.max()),
            'vo_ate_rmse_m': float(np.sqrt(np.mean([r['vo_position_error_m']**2 for r in rows]))),
            'lidar_ate_rmse_m': float(np.sqrt(np.mean([r['lidar_position_error_m']**2 for r in rows]))),
            'tolerances': {str(t): {k: assess(d,e,v,t) for k,v in (
                ('disagreement_only',0.), ('source_margin',margin), ('oracle_reference_error',b))}
                for t in TOLERANCES}}
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    result = run(a.root)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps({d:{'reference_error_coverage':v['reference_error_coverage'],
                         'primary':v['tolerances']['5.0']} for d,v in result['evaluation'].items()}, indent=2))


if __name__ == '__main__':
    main()
