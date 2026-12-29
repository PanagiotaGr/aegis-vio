"""Offline cross-covariance audit on real NTU native LIVO/LIO artifacts."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

NS = 1_000_000_000
LEVER = np.array([-.293656, -.012288, -.273095])
BAGS = {'eee_03': '1539fdbe89487ffdff543afad9e58971c4334c679d474cbdfc3bd378d31507c8',
        'nya_02': '00c98142333fc4e77aff5cd9f2752dde69c5acb71cd40c81d3dbd2694b143452'}
RIDGE = 1e-6


def load(path, seq, mode):
    with ZipFile(path) as z:
        report = json.loads(z.read('report.json'))
        raw, ref = z.read('trajectory.tum'), z.read('leica_reference.csv')
        profile = z.read('NTU_VIRAL.yaml').decode()
    if (report['bag_sha256'] != BAGS[seq] or report['reference_used_for_estimation']
            or hashlib.sha256(raw).hexdigest() != report['trajectory_sha256']
            or f'img_en: {int(mode == "livo")}' not in profile):
        raise ValueError('Unverified input')
    a = np.loadtxt(io.BytesIO(raw), ndmin=2)
    t = np.rint(a[:, 0]*NS).astype(np.int64)
    if (a.shape[1] != 8 or not np.isfinite(a).all() or np.any(np.diff(t) <= 0)
            or np.any(abs(np.linalg.norm(a[:, 4:], axis=1)-1.) > 1e-3)):
        raise ValueError('Invalid trajectory')
    return t, a[:, 1:4]+Rotation.from_quat(a[:, 4:]).apply(LEVER), ref, report['trajectory_sha256']


def interpolate(t, p, q):
    j = np.searchsorted(t, q)
    exact = (j < len(t)) & (t[np.minimum(j, len(t)-1)] == q)
    hi = np.clip(j, 1, len(t)-1)
    lo = hi-1
    gap = t[hi]-t[lo]
    valid = exact | ((j > 0) & (j < len(t)) & (gap <= 200_000_000))
    w = np.clip((q-t[lo])/gap, 0., 1.)
    out = (1-w[:, None])*p[lo]+w[:, None]*p[hi]
    out[exact] = p[j[exact]]
    return out, valid


def rotation(a, b):
    u, s, vt = np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)))
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(u@vt)
    return u@d@vt, s


def windows(livo, lio, seq):
    a, b = load(livo, seq, 'livo'), load(lio, seq, 'lio')
    if a[2] != b[2]:
        raise ValueError('Reference mismatch')
    ref = np.genfromtxt(io.BytesIO(a[2]), delimiter=',', names=True,
                        dtype=[('timestamp_ns','i8'),('x','f8'),('y','f8'),('z','f8')])
    q = ref['timestamp_ns']
    gt = np.column_stack([ref[n] for n in ('x','y','z')])
    if np.any(np.diff(q) <= 0) or not np.isfinite(gt).all():
        raise ValueError('Invalid reference')
    pa, va = interpolate(a[0], a[1], q)
    pb, vb = interpolate(b[0], b[1], q)
    common = va & vb
    prefix = common & (q <= q[0]+20*NS)
    ra, sa = rotation(pa[prefix], gt[prefix])
    rb, sb = rotation(pb[prefix], gt[prefix])
    # Separate reference rotations are offline only; not a deployable residual.
    start = np.flatnonzero(common & (q > q[0]+20*NS))
    end = np.minimum(np.searchsorted(q, q[start]+NS), len(q)-1)
    valid = common[end] & (abs(q[end]-q[start]-NS) <= 75_000_000)
    start, end = start[valid], end[valid]
    take, last = [], -1
    for k, (i,j) in enumerate(zip(start,end)):
        if q[i] >= last:
            take.append(k)
            last = q[j]
    i,j = start[take],end[take]
    truth = gt[j]-gt[i]
    e1, e2 = (pa[j]-pa[i])@ra-truth, (pb[j]-pb[i])@rb-truth
    return e1, e2, q[i]-q[0], q[j]-q[0], {'prefix_rows':int(prefix.sum()),
        'singular_values_livo':sa.tolist(),'singular_values_lio':sb.tolist(),
        'trajectory_sha256':[a[3],b[3]],'reference_sha256':hashlib.sha256(a[2]).hexdigest(),
        'common_reference_rows':int(common.sum()),'windows':len(i)}


def fit(e1, e2):
    if e1.shape != e2.shape or e1.ndim != 2 or e1.shape[1] != 3 or len(e1)< 10:
        raise ValueError('Insufficient paired vectors')
    if not np.isfinite(e1).all() or not np.isfinite(e2).all():
        raise ValueError('Nonfinite error')
    joint = np.cov(np.column_stack([e1,e2]),rowvar=False,ddof=1)
    p1,p2,c = joint[:3,:3],joint[3:,3:],joint[:3,3:]
    independent = p1+p2
    correlated = independent-c-c.T
    direct = np.cov(e1-e2,rowvar=False,ddof=1)
    if not np.allclose(correlated,direct,rtol=1e-10,atol=1e-12):
        raise ValueError('Covariance identity failed')
    return (e1-e2).mean(0), independent, correlated, c


def evaluate(e1,e2,mean,ind,corr):
    d=e1-e2-mean
    result={'windows':len(d),'livo_rmse_m':float(np.sqrt(np.mean(np.sum(e1**2,axis=1)))),
        'lio_rmse_m':float(np.sqrt(np.mean(np.sum(e2**2,axis=1)))),'disagreement_rmse_m':float(np.sqrt(np.mean(np.sum((e1-e2)**2,axis=1))))}
    for name,p in [('independent',ind),('cross_covariance',corr)]:
        score=np.einsum('ni,ij,nj->n',d,np.linalg.inv(p+RIDGE*np.eye(3)),d)
        result[name]={'mean_score':float(score.mean()),'coverage_chi2_95':float(np.mean(score<=chi2.ppf(.95,3))),
                      'covered':int(np.sum(score<=chi2.ppf(.95,3))),'score_p95':float(np.quantile(score,.95))}
    return result


def study(source_livo,source_lio,target_livo,target_lio):
    a,b,start,end,source=windows(source_livo,source_lio,'eee_03')
    c,d,_,_,target=windows(target_livo,target_lio,'nya_02')
    cal=end<=60*NS
    test=start>=60*NS
    mean,ind,corr,cross=fit(a[cal],b[cal])
    return {'scope':'offline_reference_aligned_vector_covariance_audit_not_online_integrity',
        'source':source,'target':target,'calibration_windows':int(cal.sum()),'ridge_m2':RIDGE,
        'residual_mean_m':mean.tolist(),'cross_covariance_m2':cross.tolist(),
        'independent_covariance_m2':ind.tolist(),'correlated_covariance_m2':corr.tolist(),
        'trace_ratio_correlated_to_independent':float(np.trace(corr)/np.trace(ind)),
        'source_calibration':evaluate(a[cal],b[cal],mean,ind,corr),
        'source_later':evaluate(a[test],b[test],mean,ind,corr),
        'target_all_after_prefix':evaluate(c,d,mean,ind,corr)}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source-livo','source-lio','target-livo','target-lio','output'):
        p.add_argument('--'+name,required=True,type=Path)
    a=p.parse_args()
    a.output.write_text(json.dumps(study(a.source_livo,a.source_lio,a.target_livo,a.target_lio),indent=2,allow_nan=False)+'\n')

END_FILE
printf# Paired vector covariance and body-frame residual audit (development)

Executed locally on four original native FAST-LIVO2 artifacts: eee_03 LIVO 17110391971, LIO 17108513264; nya_02 LIVO 17118372644, LIO 17118841395. Verified reported bag and trajectory SHA256 and modality profiles. No new sensor replay. Both recordings are now development data; sbs_02 untouched. Use either script with --source-livo, --source-lio, --target-livo, --target-lio pointing to those ZIPs and --output result.json.

## Reference-aligned vector covariance

Separate 20 s Leica prefix rotations, subsequent disjoint approximately 1 s windows (75 ms endpoint tolerance); eee_03 38 source calibration windows ending <=60 s, 88 later windows starting >=60 s, one crossing omitted. Cov(e1-e2)=P1+P2-C-C^T using centered paired sample covariance with ddof=1. The source fitted residual mean and matrices remain fixed. Ridge 1e-6 m^2, illustrative chi-square 3 DoF 95% threshold; not a calibrated NIS or protection level.

Trace(correlated)/Trace(independent)=0.285175. On later source windows, independence covers 88/88, empirical cross-covariance covers 83/88 (94.32%); mean score .637 vs 2.820. No formal chi-square distribution assumption established. This illustrates mis-scaling from ignoring correlations, not proven detection improvement. Target prefix is nearly stationary: LIVO singular values [.0005781853,.0000066616,.0000025547], LIO [.0001667394,.0000123082,.0000020026], versus source singular values on order hundreds/thousands. Target separate prefix rotations are not reliable. Raw target reference-aligned diagnostic gives 15/358 vs 11/358 coverage; these cannot be interpreted as physical covariance transfer or actual displacement errors because alignment is ill-conditioned. Preserve as failed evaluation, not evidence that target estimator diverged.

## Reference-free body-frame motion residual

For each estimator, express body-origin displacement at end of 1 s window in its own estimated start-body axes: R(start)^T [p(end)-p(start)]. Subtract nominally comparable local-body vectors; rotation disagreement from relative rotations. Interpolate translation and SO(3) with header-time brackets within 200 ms and deadline end+150 ms. Grid from estimator timestamps, not reference. No Leica or estimated absolute frame alignment. Nominal body axes are comparable but orientation estimation errors contribute to residual; residual does not bound individual error. Body-origin vector differs from prism displacement used above.

Fit centered residual covariance and mean on first 60 source windows; frozen ridge 1e-6 m^2. Source later 120 and target 428 supported (all scheduled). Source calibration coverage 53/60 (88.33%), source later 98/120 (81.67%), target 362/428 (84.58%). Translation disagreement RMSE respectively .0256562, .0216368, .0223646 m; rotation p95 .324908, .246674, .231024 degrees. Thus source covariance is under-covering already on its calibration sample, and target transfer also under-covers. No calibrated 95% coverage claim. Neither experiment separates common sensor errors from alignment or shared reference noise; neither measures online fault-detection utility. Header-time causality is not receipt/compute causality. No covariance fusion, safety, map recovery, or novelty claim. Software fixtures pending CI. Next: characterize residual distribution and independent observables without examining sbs_02; freeze a useful monitor before new recording evaluation.

END_FILE
printf# Results registry — 2026-12-17

Recorded sensor evidence (not synthetic):
- [Real EuRoC and KITTI audit](REAL_DATA_AUDIT_2026_12_17.md) — run 50005305767.
- [Real KISS-ICP and domain adaptation audit](DOMAIN_ADAPTIVE_AUDIT.md) — run 50006005449 and local real CSV analysis.
- [Real health predictor](REAL_HEALTH_STUDY.md) and [matched retention](SELECTIVE_INTEGRITY_2026_12_17.md) — local analysis of original real replay artifacts.
- [Frozen additional-recording evaluation](FROZEN_SELECTIVE_2026_12_17.md) — run 50009470839.
- [Causal shadow-policy pilot](ONLINE_INTEGRITY_2026_12_17.md) and [additional recordings](SHADOW_ADDITIONAL_2026_12_17.md) — run 50010678151.
- [Observed recovery audit](RECOVERY_AUDIT_2026_12_17.md) — retrospective real CSV analysis, not active recovery.
- [Recovered OpenVINS comparison](OPENVINS_RECOVERED_2026_12_17.md) — run 50008869235, local analysis of real saved trajectories after automation failed at Git metadata capture; retry and divergence diagnosis pending.

Store reports by immutable run ID, source SHA, configuration, commands, dependencies, input provenance, split IDs and failures. Do not commit raw sensor data without checking license. No synthetic evidence for scientific claims. No missing metrics filled with zeros. Separate retrospective, causal shadow, physical closed-loop and oracle-assisted analyses. The five Machine Hall recordings are now examined data; future confirmatory work requires a new frozen split. See [evidence-backed draft](../paper/PREDICTIVE_INTEGRITY.md).

- [Feature ablation and recording-level sensitivity](FEATURE_ABLATION_2026_12_17.md) — executed on seven original recorded-data artifacts, exact reproduction of prior AURC, post-hoc diagnostics only.

- [Speed-stratified selective ranking](SPEED_STRATIFIED_2026_12_17.md) — executed post-hoc control for estimated speed; substantially reduced gains and strong elapsed-time comparator.

- [Motion-normalized error](MOTION_NORMALIZED_2026_12_17.md) — post-hoc real EuRoC negative result.
- [Completed TUM-VI transfer](TUM_VI_TRANSFER_2026_12_17.md) — run 50015884286, frozen independent dataset evaluation, mixed ranking and poor threshold transfer.
- [Completed OpenVINS retry](OPENVINS_RETRY_2026_12_17.md) — run 50012971433; both jobs passed, MH_04 estimator divergence repeated.

- [Cross-domain causal threshold audit](CROSS_DOMAIN_CALIBRATION_2026_12_17.md) — executed post-hoc on real TUM-VI data, full-stream causal decisions, negative risk/availability result.

- [Reference-conditioned endpoint interval](REFERENCE_INTERVAL_2026_12_17.md) — actual post-hoc KITTI audit; additional-recording source-margin protocol frozen, results pending.

- [OpenVINS completed partial ablation and frozen profile validation protocol](OPENVINS_ABLATION_PARTIAL_2026_12_17.md) — run 50014200616, two completed profiles, dynamic-only pending; additional external configuration evaluation pending.

- [Completed OpenVINS common-support audit](OPENVINS_COMMON_SUPPORT_2026_12_17.md) — actual four-profile artifacts, prefix-only alignment, dynamic-only result, all divergences retained.

- [Real EuRoC cross-revision repeatability](REPLAY_REPEATABILITY_2026_12_17.md) — eight actual artifacts, 8/16 identical trajectory CSVs, maximum ATE change 7.3 mm and instantaneous position difference 7.7 cm.

- [Completed frozen KITTI reference transfer](KITTI_REFERENCE_TRANSFER_2026_12_17.md) — run 50020606423; primary null result, secondary tradeoffs, reference-margin undercoverage; all 24 decision tables independently recomputed from actual artifact.

- [NTU VIRAL raw-sensor audit](NTU_VIRAL_AUDIT_2026_12_17.md) — actual eee_03 ingestion, run 50025355504; calibration extraction pending.
- [Completed frozen OpenVINS validation](OPENVINS_FROZEN_VALIDATION_2026_12_17.md) — run 50021280108, two additional actual EuRoC recordings.

- [NTU VIRAL original calibration verification](NTU_VIRAL_CALIBRATION_2026_12_17.md) — run 50026616261, actual geometry checks, explicit camera shift signs and duplicate IMU noise key; no estimator replay.

- [Completed NTU VIRAL independent odometry](NTU_VIRAL_ODOMETRY_2026_12_17.md) — run 50030192501, actual stereo and dual LiDAR replay; strong horizontal LiDAR, VO near-stall, vertical drift. [FAST-LIVO2 preflight](../FAST_LIVO2_NTU_PREFLIGHT.md) verifies upstream geometry only.

- [Completed real NTU visual tracking diagnostics and LiDAR timing protocol](NTU_VISUAL_DIAGNOSTICS_2026_12_17.md) — run 50033369134; 15 baseline updates, 302/445 adjacent gate passes; no recovery claim. Point timing audit pending.

- [NTU VIRAL update freshness and relative motion support](NTU_MOTION_SUPPORT_2026_12_17.md) — executed offline on original actual odometry CSVs; row freshness substantially overstates successful visual update support. No error or safety claim.

- [NTU delayed common-time motion comparison](NTU_COMMON_MOTION_2026_12_17.md) — actual local artifact analysis, matched 1801 LiDAR windows, no reduction in p95 disagreement from interpolation.

- [Completed real NTU LiDAR timing audit and paired deskew protocol](NTU_LIDAR_TIMING_2026_12_17.md) — run 50035103776 and completed deskew run 50035809743; see [paired results](NTU_MODALITY_DESKEW_RESULTS_2026_12_17.md).
- [Completed NTU FAST-LIVO2 modality ablation and deskew results](NTU_MODALITY_DESKEW_RESULTS_2026_12_17.md) — runs 50039044105 and 50035809743, mixed deskew effects and nearly identical LIVO/LIO ATE on development recording.

- [NTU shared-estimator error diagnostic](NTU_SHARED_ERROR_2026_12_17.md) — actual LIVO/LIO saved trajectories, prefix-only reference alignment, sensitivity to alignment conditioning; agreement does not bound individual error. Development only.

- [Source-group-aware scalar integrity prototype](NTU_GROUP_INTEGRITY_2026_12_17.md) — executed on actual eee_03 trajectories, chronological source split; naive misses, conservative abstention and no primary bad windows; frozen transfer margins.

- [Completed frozen NTU nya_02 integrity transfer](NTU_NYA02_TRANSFER_2026_12_17.md) — actual three native replays, 388 matched windows; negative primary result, unchanged six false accepts and reduced availability. No target tuning.

- [NTU vector covariance and reference-free body-frame residual audit](NTU_VECTOR_COVARIANCE_2026_12_17.md) — actual saved LIVO/LIO trajectories; cross-covariance changes source scale, target prefix ill-conditioned, body-frame covariance undercovers. Development only.

END_FILE
printf"""Software-only checks of covariance and local-frame invariance."""
import numpy as np
from scipy.spatial.transform import Rotation

from research.map_integrity.ntu_body_residual import relative
from research.map_integrity.ntu_cross_covariance import fit


def test_cross_covariance_identity():
    x = np.arange(60, dtype=float).reshape(20, 3)
    y = 0.8*x
    _, ind, corr, c = fit(x, y)
    np.testing.assert_allclose(corr, np.cov(x-y, rowvar=False))
    np.testing.assert_allclose(corr, ind-c-c.T)
    assert np.trace(corr) < np.trace(ind)


def test_body_relative_is_invariant_to_world_transform():
    t = np.array([0, 1_000_000_000])
    p = np.array([[0., 0., 0.], [1., 2., 3.]])
    r = np.repeat(np.eye(3)[None], 2, axis=0)
    end = t[1:]
    g = Rotation.from_rotvec([.2, -.3, .7]).as_matrix()
    x, rx, valid = relative(t, p, r, end, end)
    y, ry, valid2 = relative(t, p@g.T+5., g@r, end, end)
    assert valid.all() and valid2.all()
    np.testing.assert_allclose(x, y, atol=1e-12)
    np.testing.assert_allclose(rx, ry, atol=1e-12)

