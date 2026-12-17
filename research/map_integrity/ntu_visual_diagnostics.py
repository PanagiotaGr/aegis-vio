"""Diagnose persistent-anchor StereoVO failures on recorded NTU VIRAL images.

The adjacent-frame probe measures local trackability only; it never provides
a global trajectory, recovers an old anchor, or changes the baseline.
"""
import argparse
import csv
import json
import subprocess
from collections import Counter, deque
from pathlib import Path

import cv2
import numpy as np

from aegis_vio.frontend.stereo_vo import StereoVO
from research.map_integrity import ntu_viral_audit as audit
from research.map_integrity import ntu_viral_calibration as calibration
from research.map_integrity.ntu_viral_odometry import CAMERA, camera_parameters, image, load_cal


class RecordedFrameVO(StereoVO):
    def _frame(self, left, right):
        self.recorded_frame = super()._frame(left, right)
        return self.recorded_frame


class AdjacentProbe(StereoVO):
    def _frame(self, left, right):
        return self.cached_frame


def failure_stage(had_anchor, landmarks, diag, updated):
    """Exclusive first failed prerequisite, without inventing internal PnP states."""
    if updated:
        return 'updated'
    if not had_anchor:
        return 'initialized' if landmarks >= 8 else 'waiting_for_initial_stereo'
    if landmarks < 8:
        return 'current_stereo_insufficient'
    matches, inliers = diag['matches'], diag['inliers']
    if matches < 8:
        return 'temporal_matches_insufficient'
    if inliers < 8 or inliers/matches < .35:
        return 'pnp_inlier_gate'
    return 'other_pnp_or_transform_gate'


def run(bag, cal_dir):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    k0, d0, t0 = camera_parameters(load_cal(cal_dir/'camera_left.yaml'), CAMERA[0])
    k1, d1, t1 = camera_parameters(load_cal(cal_dir/'camera_right.yaml'), CAMERA[1])
    cv2.setNumThreads(1)
    args = (k0, d0, k1, d1, t0, t1, (752, 480), np.eye(4))
    baseline, probe = RecordedFrameVO(*args), AdjacentProbe(*args)
    store = get_typestore(Stores.ROS1_NOETIC)
    queue = {k: deque() for k in CAMERA}
    last, dropped = {}, dict.fromkeys(CAMERA, 0)
    anchor_t, previous_t, previous_anchor = None, None, None
    rows = []
    with Reader(bag) as reader:
        connections = [c for c in reader.connections if c.topic in CAMERA]
        if {c.topic for c in connections} != set(CAMERA):
            raise ValueError('Missing cameras')
        for c, _, raw in reader.messages(connections=connections):
            if c.msgtype != audit.TOPICS[c.topic]:
                raise ValueError('Unexpected camera message')
            msg = store.deserialize_ros1(raw, c.msgtype)
            t = audit.stamp_ns(msg)
            if c.topic in last and t <= last[c.topic]:
                raise ValueError('Nonmonotonic camera time')
            last[c.topic] = t
            queue[c.topic].append((t, image(msg)))
            if len(queue[c.topic]) > 50:
                raise ValueError('Camera synchronization backlog')
            while all(queue[k] for k in CAMERA):
                a, b = (queue[k][0] for k in CAMERA)
                delta = a[0]-b[0]
                if abs(delta) > 3_000_000:
                    k = CAMERA[0] if delta < 0 else CAMERA[1]
                    queue[k].popleft()
                    dropped[k] += 1
                    continue
                for k in CAMERA:
                    queue[k].popleft()
                stamp = a[0]
                had_anchor = baseline.anchor is not None
                age = None if anchor_t is None else (stamp-anchor_t)*1e-9
                cv2.setRNGSeed(7)
                pose, diag = baseline.update(a[1], b[1])
                updated = pose is not None
                frame_diag = baseline.frame_diagnostics.copy()
                current_anchor = baseline.recorded_frame[2]
                if updated or (not had_anchor and baseline.anchor is not None):
                    anchor_t = stamp
                stage = failure_stage(had_anchor, frame_diag['landmarks'], diag, updated)
                # Reuse exactly the current frame's computed features. The probe
                # starts from the immediately preceding stereo frame, not truth.
                eligible = (previous_anchor is not None and previous_t is not None
                            and 0 < stamp-previous_t <= 200_000_000)
                probe_updated, probe_stage = None, 'ineligible'
                probe_matches, probe_inliers = None, None
                if eligible:
                    probe.cached_frame = baseline.recorded_frame
                    probe.anchor = previous_anchor
                    probe.T_w_rect = probe.T_b_rect.copy()
                    cv2.setRNGSeed(7)
                    local_pose, local_diag = probe.update(None, None)
                    probe_updated = local_pose is not None
                    probe_stage = failure_stage(True, frame_diag['landmarks'], local_diag, probe_updated)
                    probe_matches, probe_inliers = local_diag['matches'], local_diag['inliers']
                rows.append({'timestamp_ns': stamp, 'stereo_offset_ns': delta,
                             **frame_diag, 'anchor_age_s_before_update': age,
                             'baseline_updated': updated, 'baseline_stage': stage,
                             'baseline_matches': diag['matches'], 'baseline_inliers': diag['inliers'],
                             'adjacent_eligible': eligible, 'adjacent_updated': probe_updated,
                             'adjacent_stage': probe_stage, 'adjacent_matches': probe_matches,
                             'adjacent_inliers': probe_inliers})
                previous_t, previous_anchor = stamp, current_anchor
    for k in CAMERA:
        dropped[k] += len(queue[k])
    if len(rows) < 30:
        raise ValueError('Insufficient recorded stereo pairs')
    return rows, dropped


def summarize(rows):
    eligible = [r for r in rows if r['adjacent_eligible']]
    stale = [r for r in eligible if r['anchor_age_s_before_update'] is not None
             and r['anchor_age_s_before_update'] >= 1. and not r['baseline_updated']]
    return {'pairs': len(rows),
            'baseline_updates': sum(r['baseline_updated'] for r in rows),
            'baseline_stage_counts': dict(Counter(r['baseline_stage'] for r in rows)),
            'adjacent_eligible': len(eligible),
            'adjacent_updates': sum(bool(r['adjacent_updated']) for r in eligible),
            'adjacent_stage_counts': dict(Counter(r['adjacent_stage'] for r in eligible)),
            'paired_baseline_updates': sum(r['baseline_updated'] for r in eligible),
            'adjacent_only_updates': sum(bool(r['adjacent_updated']) and not r['baseline_updated']
                                         for r in eligible),
            'baseline_only_updates': sum(r['baseline_updated'] and not bool(r['adjacent_updated'])
                                         for r in eligible),
            'stale_failed_baseline_eligible': len(stale),
            'stale_failed_baseline_adjacent_updates': sum(bool(r['adjacent_updated']) for r in stale),
            'max_baseline_anchor_age_s': max((r['anchor_age_s_before_update'] for r in rows
                                             if r['anchor_age_s_before_update'] is not None),
                                            default=None)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive', type=Path, required=True)
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    digest = audit.sha256(a.archive)
    if digest != audit.ARCHIVE_SHA256:
        raise ValueError('Archive differs from audited source')
    a.work.mkdir(parents=True, exist_ok=True)
    cal_dir = a.work/'calibration'
    cal = calibration.extract(a.archive, cal_dir)
    bag = a.work/'eee_03.bag'
    audit.extract_bag(a.archive, bag)
    rows, dropped = run(bag, cal_dir)
    result = {'scope': 'real_ntu_viral_visual_trackability_diagnostic_not_global_recovery',
              'revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
              'archive_sha256': digest, 'bag_sha256': audit.sha256(bag),
              'calibration_sha256': {k: v['sha256'] for k, v in cal.items()},
              'opencv_version': cv2.__version__, 'numpy_version': np.__version__,
              'unmatched': dropped, **summarize(rows)}
    a.output.mkdir(parents=True, exist_ok=True)
    with (a.output/'frames.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (a.output/'report.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
