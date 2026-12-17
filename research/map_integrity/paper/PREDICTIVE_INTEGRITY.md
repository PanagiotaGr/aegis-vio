# Predicting short-horizon visual-inertial localization degradation under recording shift

**AEGIS-VIO working manuscript, evidence-backed draft — 2026-12-17. Not submission ready.**

## Abstract

Visual-inertial odometry (VIO) health scores do not necessarily rank future localization error reliably across environments, and thresholds calibrated on one environment may fail to transfer. We investigate a lightweight causal ridge predictor using estimator diagnostics to rank one-second translational displacement error. On real EuRoC stereo–IMU replay, the predictor is fitted on two Vicon Room recordings and evaluated on five Machine Hall recordings with two variants of the same experimental structureless estimator. At equal retrospective retention, the predictor reduces discrete area under the event-risk–coverage curve (AURC) by approximately 8–24% relative to the existing AEGIS risk score across ten backend–recording pairs. Six pairs are from a frozen additional-recording evaluation; four are exploratory. Improvements also appear on non-overlapping target windows. In a frozen transfer to two real TUM-VI room recordings, AURC improves in three of four backend–recording pairs, but gains are small and elapsed time alone is better in three of four. Source thresholds retain only 17–19% of windows for the ridge predictor, with a higher conditional event rate than current risk in each pair. The results therefore do not establish systematic cross-dataset improvement. Moreover, causal threshold transfer and conservative re-entry policies show substantial availability losses, and a real KITTI development pilot does not consistently improve mapping over KISS-ICP. The results support further study of predictive ranking, not certified integrity, deployment readiness, or superiority over external VIO methods.

## 1. Research questions and scope

RQ1: Do current and recent estimator diagnostics rank short-horizon displacement error better than the existing AEGIS risk score? RQ2: Does the ranking transfer across recordings at equal retrospective retention? RQ3: Can causal admission policies reduce accepted bad measurements without prolonged abstention? RQ4: Does downstream map protection add value beyond a strong independent LiDAR baseline? RQ1 shows positive EuRoC evidence; RQ2 shows mixed independent-dataset results, and RQ3–4 remain unresolved.

## 2. Related work

SUPER (https://arxiv.org/abs/2512.14189) explicitly studies sensitivity-based uncertainty-aware performance and risk assessment, so predicting degradation alone is not a novelty claim. OpenVINS (https://doi.org/10.1109/ICRA40945.2020.9196524) provides an external VIO reference; the default-configuration comparison has completed, but divergence diagnosis is pending. KISS-ICP (https://doi.org/10.1109/LRA.2023.3236571) provides a strong LiDAR-only reference. BundleFusion (https://arxiv.org/abs/1604.01093) demonstrates prior map reintegration. See ../RELATED_WORK.md and ../EXTERNAL_BASELINES.md. A full novelty and method comparison is required before submission.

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

### 4.3 Frozen cross-dataset transfer

TUM-VI room1/room2 actual stereo–IMU replay completed with an isolated fisheye adapter, unchanged structureless backend and reference-assisted initialization. The original EuRoC source model is frozen. AURC current/ridge: fixed room1 .25590/.25005, fixed room2 .28912/.28677, adaptive room1 .22389/.22111, adaptive room2 .27652/.28590. Equal-room macro AURC improves 1.50% fixed and worsens 1.32% adaptive. Elapsed-only outperforms ridge in three of four all-window comparisons and all four nonoverlap comparisons. The source ridge80 cutoff retains only 16.80–19.34% of labeled windows and raises conditional retained event rate versus source current-risk80 in all four. This is mixed ranking transfer and poor operating-point transfer, not robust generalization. See ../results/TUM_VI_TRANSFER_2026_12_17.md.

Post-hoc causal threshold adaptation on the same TUM-VI streams uses the previous ten-second rolling percentile, with all frames included regardless of reference availability. Ridge retention rises from 16.80–19.34% to 59.75–63.66%, but retained event fractions increase to 51.61–68.87%, above unfiltered prevalence in every pair. A current diagnostic guard barely changes the results. Source caps restore conservatism without demonstrating a better operating point. Thus relative score adaptation does not provide absolute risk calibration under shift. See ../results/CROSS_DOMAIN_CALIBRATION_2026_12_17.md; no new independent validation or online control is claimed.

### 4.4 Calibration, online decisions and recovery

Nominal 95% covariance inflation reaches only about 78–87% mean held-out coverage for the four internal estimators. Label-free rolling threshold adaptation increases retention but also admits more error events. Additional-recording shadow policies with health guards retain 18.71–42.55% of windows; 0.5 s dwell further reduces availability and worsens conditional risk on MH_03. In exploratory recovery episodes, 0.5 s dwell has no observed premature reentries but misses 43/49 observed good opportunities. These are retrospective labels, not active recovery trials. See ../results/DOMAIN_ADAPTIVE_AUDIT.md, ../results/RECOVERY_AUDIT_2026_12_17.md and ../results/SHADOW_ADDITIONAL_2026_12_17.md.

### 4.5 Mapping pilot

KITTI actual stereo VO and LiDAR on 60-frame prefixes, not full VIO mapping. KISS-ICP substantially outperforms VO-only mapping; delayed-consistency mapping is not consistently superior to KISS-ICP. Reference endpoints use the same scans transformed by OXTS, not independent occupancy ground truth. See ../results/DOMAIN_ADAPTIVE_AUDIT.md. Treat this as negative exploratory evidence, not main contribution.

### 4.6 External VIO

The automated retry completed on V1_02 and MH_04 (see ../results/OPENVINS_RETRY_2026_12_17.md). OpenVINS aligned ATE is 0.04533 m on V1_02 versus AEGIS structureless fixed 0.24740 m. On MH_04, the default OpenVINS configuration again diverges catastrophically (11723.45 m aligned ATE), whereas AEGIS structureless fixed gives 0.59567 m. Report this as estimator divergence, not nominal ATE superiority. Two completed ablations show that fixed calibration alone does not prevent divergence, whereas fixed calibration plus dynamic initialization yields 0.18320 m aligned ATE on MH_04, outperforming the AEGIS structureless variants on the associated support. The completed dynamic-only profile gives 0.11940 m full aligned ATE. On the common 1875 timestamp intersection, fitting alignment on the first 5 s only gives subsequent ATE 0.35667 m dynamic-only and 0.34644 m combined, versus 1.09296 m AEGIS structureless fixed. This is post-hoc reference-based alignment, not an independent trial. See ../results/OPENVINS_COMMON_SUPPORT_2026_12_17.md. This is post-selection development evidence on the same recording, not an independent superiority claim. A frozen external-profile evaluation on MH_02 and V1_03 is specified before those outputs; see ../results/OPENVINS_ABLATION_PARTIAL_2026_12_17.md. The frozen combined OpenVINS profile also completed V1_03 and MH_02 with aligned ATE 0.05475 m and 0.10492 m, versus AEGIS structureless fixed 0.22880 m and 0.72013 m. See ../results/OPENVINS_FROZEN_VALIDATION_2026_12_17.md. Different initialization and calibration limit fairness. Do not compare aligned external values to unaligned internal values.

A post-hoc KITTI endpoint audit explicitly accounts for possible reference-odometry error through a conditional triangle-inequality interval. An illustrative 0.5 m margin removes one observed false acceptance at the descriptive 5 m tolerance on the two previously examined prefixes, at the cost of abstention. Coverage is not uniformly 95%; no new positive claim is established. The frozen additional-recording protocol completed on KITTI 0009/0011: a source empirical 95th-percentile LiDAR margin of 0.72977 m covers only 32/59 reference errors in each target drive. At the primary 5 m tolerance neither policy has observed false accepts (67/118 accepted for both), so no primary improvement is established. Secondary 1 m and 2 m tolerances reduce observed false accepts from 12 to 0 and 4 to 0, respectively, with fewer accepted scans. This is a risk/availability tradeoff, not a calibrated guarantee. See ../results/KITTI_REFERENCE_TRANSFER_2026_12_17.md. See ../results/REFERENCE_INTERVAL_2026_12_17.md.

## 5. Limitations and next work

Five EuRoC Machine Hall and two TUM-VI room evaluation recordings, two correlated estimator variants, limited target environments, overlapping windows, reference-assisted initialization, no independent safety verification. Even non-overlap windows remain temporally dependent. No proof of calibrated probability, physical fault diagnosis, or closed-loop navigation benefit. Need fresh independent recordings for any new method, an external risk-prediction baseline, a fixed evaluation protocol and independent real recovery trials before submission. Do not tune on the frozen evaluation outputs and reuse them as pristine held-out data.

## 6. Conclusion

Causal diagnostics improve predictive ranking on real EuRoC recordings at matched retention, but the frozen TUM-VI transfer is mixed and simple elapsed time remains competitive. Motion-independent fault prediction, threshold transfer and reliable availability remain unresolved. No safety guarantee, general map superiority or verified active recovery is claimed.

## Reproducibility

Code, run IDs and source revisions in ../results/README.md. Cross-revision replays of the four original EuRoC recordings reproduce 8/16 CSVs byte-for-byte; the largest ATE difference is 0.007273 m, but maximum instantaneous position difference reaches 0.077355 m on MH_01. All reference associations and visual update flags agree. This is numerical repeatability, not independent validation; retain original immutable source artifacts for predictor evaluation. See ../results/REPLAY_REPEATABILITY_2026_12_17.md. Main evidence is recorded sensor data; synthetic experiments are software regression/debugging only and are excluded from the above scientific results.

