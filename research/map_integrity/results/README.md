# Results registry — 2026-12-17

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
