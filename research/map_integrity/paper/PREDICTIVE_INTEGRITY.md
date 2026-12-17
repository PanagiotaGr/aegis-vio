# Predicting short-horizon visual-inertial localization degradation under recording shift

**AEGIS-VIO working manuscript, evidence-backed draft — 2026-12-17. Not submission ready.**

## Abstract

Visual-inertial odometry (VIO) health scores do not necessarily rank future localization error reliably across environments, and thresholds calibrated on one environment may fail to transfer. We investigate a lightweight causal ridge predictor using estimator diagnostics to rank one-second translational displacement error. On real EuRoC stereo–IMU replay, the predictor is fitted on two Vicon Room recordings and evaluated on five Machine Hall recordings with two variants of the same experimental structureless estimator. At equal retrospective retention, the predictor reduces discrete area under the event-risk–coverage curve (AURC) by approximately 8–24% relative to the existing AEGIS risk score across ten backend–recording pairs. Six pairs are from a frozen additional-recording evaluation; four are exploratory. Improvements also appear on non-overlapping target windows. However, causal threshold transfer and conservative re-entry policies show substantial availability losses, and a real KITTI development pilot does not consistently improve mapping over KISS-ICP. The results support further study of predictive ranking, not certified integrity, deployment readiness, or superiority over external VIO methods.

## 1. Research questions and scope

RQ1: Do current and recent estimator diagnostics rank short-horizon displacement error better than the existing AEGIS risk score? RQ2: Does the ranking transfer across recordings at equal retrospective retention? RQ3: Can causal admission policies reduce accepted bad measurements without prolonged abstention? RQ4: Does downstream map protection add value beyond a strong independent LiDAR baseline? RQ1–2 show preliminary positive evidence; RQ3–4 remain unresolved.

## 2. Related work

SUPER (https://arxiv.org/abs/2512.14189) explicitly studies sensitivity-based uncertainty-aware performance and risk assessment, so predicting degradation alone is not a novelty claim. OpenVINS (https://doi.org/10.1109/ICRA40945.2020.9196524) provides an external VIO reference; a preliminary comparison is available; complete automated validation and failure diagnosis are pending. KISS-ICP (https://doi.org/10.1109/LRA.2023.3236571) provides a strong LiDAR-only reference. BundleFusion (https://arxiv.org/abs/1604.01093) demonstrates prior map reintegration. See ../RELATED_WORK.md and ../EXTERNAL_BASELINES.md. A full novelty and method comparison is required before submission.

## 3. Method

Let p(t) and g(t) denote estimated and reference position. Define e(t) = norm[(p(t+h)-p(t))-(g(t+h)-g(t))], h approximately 1 s (first sample at or after 1 s, tolerance 75 ms). Event indicator is 1[e(t)>0.1 m]. This is a world-frame displacement discrepancy, not rotational RPE. Ground truth is used in labels only, apart from original AEGIS initialization.

Nine causal diagnostic features: risk, one minus quality, log(1+normalized innovation), missing innovation indicator, inverse feature count, time since visual update, trailing risk maximum, trailing quality deficit mean, and estimated speed. Fit standardized ridge regression to log(1+e/0.01 m) using equal recording weights and penalty 0.1. No test labels used to fit the predictor. See ../real_health_study.py.

Retrospective selective prediction: order by ascending score and retain k lowest-score windows, use expected uniform tie breaking, and calculate fraction of retained events. AURC is the discrete mean over k=1..N. Equal retention separates ranking from rejection rate; it is not an online decision rule. Compare quality-only, NIS-only, staleness-only, elapsed-only, current risk, random expectation, and oracle lower bound (evaluation only).

Causal shadow policies are a separate experiment: fit V1_01, calibrate V1_02, use an empirical residual margin, fixed health guards and optional dwell. No actions applied to estimator or robot. These bounds are not guaranteed under shift.

## 4. Real-data protocol and results

### 4.1 Estimator development

Actual stereo and IMU recordings, reference initial pose and velocity, 100-pair startup skip, no later reference corrections or fitted alignment for internal ATE. On V1_02, structureless fixed ATE 0.399 m versus chained fixed 5.830 m. On MH_04, 0.981 versus 5.595 m. On MH_05, 1.525 versus 6.331 m. These are internal comparisons, not leaderboard scores. See ../results/REAL_DATA_AUDIT_2026_12_17.md and ../results/RECOVERY_AUDIT_2026_12_17.md.

### 4.2 Predictive ranking

| Recording | Fixed current | Fixed ridge | Adaptive current | Adaptive ridge |
|---|---:|---:|---:|---:|
| MH_01 exploratory | .1032 | .0822 | .1051 | .0904 |
| MH_02 frozen | .1279 | .1051 | .1610 | .1419 |
| MH_03 frozen | .2276 | .1727 | .2389 | .2135 |
| MH_04 exploratory | .2696 | .2294 | .3037 | .2802 |
| MH_05 frozen | .2898 | .2574 | .3233 | .2859 |

AURC lower is better. Source: ../results/SELECTIVE_INTEGRITY_2026_12_17.md and ../results/FROZEN_SELECTIVE_2026_12_17.md. All six frozen pairs improve compared with current risk and other non-oracle baselines in AURC, including on nonoverlapping target windows. However, these ten pairs are only five recordings from Machine Hall, not ten independent experiments. No inferential significance claim.

In an equal-recording-weight aggregate of the three frozen additional recordings, mean AURC falls from .21510 to .17840 (17.06%) for the fixed backend and from .24106 to .21376 (11.33%) for the adaptive backend. Dropping each recording in turn preserves a positive mean gain. Post-hoc ablation shows a substantial contribution of estimated speed and no clear incremental benefit of the two explicit trailing-history features; this suggests that prediction of error may partly reflect motion magnitude rather than physical failure. Speed-only and elapsed-only controls are reported. Do not select a new model from these already inspected sequences. See ../results/FEATURE_ABLATION_2026_12_17.md.

A post-hoc speed-stratified audit using source-only speed quartiles finds much smaller relative AURC gains (2.79% fixed, 1.68% adaptive) within coarse speed strata on the three additional recordings. In the nonoverlap subset, elapsed-only marginally outperforms the full predictor on mean stratified AURC for both backends. Therefore the original gain cannot be interpreted as evidence of motion-independent fault prediction. See ../results/SPEED_STRATIFIED_2026_12_17.md. This additional analysis is descriptive and does not change the frozen cross-dataset protocol.

An exploratory normalized-error label divides one-second displacement discrepancy by the larger of 0.5 m and the reference path length; event threshold 0.2. Re-fitting the nine-feature model on the same source recordings worsens macro AURC versus current risk for both backends (0.13974 vs 0.10599 fixed, 0.16833 vs 0.12227 adaptive). Removing speed helps but does not establish uniform superiority. Elapsed-only remains competitive. This negative finding limits interpretation of the original absolute-error ranking result. See ../results/MOTION_NORMALIZED_2026_12_17.md.

### 4.3 Calibration, online decisions and recovery

Nominal 95% covariance inflation reaches only about 78–87% mean held-out coverage for the four internal estimators. Label-free rolling threshold adaptation increases retention but also admits more error events. Additional-recording shadow policies with health guards retain 18.71–42.55% of windows; 0.5 s dwell further reduces availability and worsens conditional risk on MH_03. In exploratory recovery episodes, 0.5 s dwell has no observed premature reentries but misses 43/49 observed good opportunities. These are retrospective labels, not active recovery trials. See ../results/DOMAIN_ADAPTIVE_AUDIT.md, ../results/RECOVERY_AUDIT_2026_12_17.md and ../results/SHADOW_ADDITIONAL_2026_12_17.md.

### 4.4 Mapping pilot

KITTI actual stereo VO and LiDAR on 60-frame prefixes, not full VIO mapping. KISS-ICP substantially outperforms VO-only mapping; delayed-consistency mapping is not consistently superior to KISS-ICP. Reference endpoints use the same scans transformed by OXTS, not independent occupancy ground truth. See ../results/DOMAIN_ADAPTIVE_AUDIT.md. Treat this as negative exploratory evidence, not main contribution.

### 4.5 External VIO

Recovered actual trajectories from the failed automation run (see ../results/OPENVINS_RECOVERED_2026_12_17.md). Local common-timestamp SE(3)-aligned ATE on V1_02: OpenVINS 0.051 m, AEGIS structureless fixed 0.247 m. On MH_04, the specific OpenVINS configuration diverged (aligned ATE 10323.8 m), while AEGIS structureless fixed gave 0.596 m. Report divergence separately, do not claim general superiority. Initialization and calibration differ, and complete automated comparison needs a retry. Do not compare aligned external values directly to unaligned internal table.

## 5. Limitations and next work

Only five evaluation recordings, two correlated estimator variants, one target environment, overlapping windows, reference-assisted initialization, no independent safety verification. Even non-overlap windows remain temporally dependent. No proof of calibrated probability, physical fault diagnosis, or closed-loop navigation benefit. Need a new dataset with documented calibration and real sensor logs, external baseline including relevant risk predictor, fixed evaluation protocol, and independent real recovery trials before a submission. Do not tune on the frozen evaluation outputs and reuse them as pristine held-out data.

## 6. Conclusion

Causal diagnostics show a promising predictive-ranking improvement on real EuRoC recordings at matched retention. Transferring operating thresholds and restoring reliable availability remain open. No safety guarantee, general map superiority or verified active recovery is claimed.

## Reproducibility

Code, run IDs and source revisions in ../results/README.md. Main evidence is recorded sensor data; synthetic experiments are software regression/debugging only and are excluded from the above scientific results.

The successful automated V1_02 retry reports OpenVINS aligned ATE 0.04533 m on 1570 common timestamps; AEGIS structureless fixed 0.24740 m. See ../results/OPENVINS_V102_RETRY_2026_12_17.md. These are configuration-specific, not matched-initialization results.
