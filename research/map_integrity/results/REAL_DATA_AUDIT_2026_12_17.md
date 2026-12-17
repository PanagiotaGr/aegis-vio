# Real-data experiment audit — 2026-12-17

Source revision `106c5f8b21f3e0081ca7494a18067980f296b7e3`. All six jobs of [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767) completed successfully. Values were extracted from the completed job logs and downloaded JSON artifacts; success indicates execution, not hypothesis confirmation. No synthetic results are included. No independent reproduction is claimed.

## EuRoC: actual stereo/IMU, unaligned ATE RMSE in metres

| Sequence | Stereo pairs | Fixed | Adaptive | Pixel fixed | Pixel adaptive |
|---|---:|---:|---:|---:|---:|
| V1_01_easy (calibration) | 2771 | 3.913333 | 3.924064 | 0.438828 | 0.513740 |
| V1_02_medium (calibration) | 1571 | 5.830293 | 4.455524 | 0.398536 | 0.408355 |
| MH_01_easy (evaluation) | 3538 | 4.823443 | 4.821877 | 1.042851 | 1.014288 |
| MH_04_difficult (evaluation) | 1876 | 5.594572 | 5.600529 | 0.980520 | 1.045075 |

Initial ground-truth pose and velocity, zero biases, fixed startup skip of 100 pairs; no fitted alignment or subsequent ground-truth corrections. Same recorded input per method. MH_01_easy job [log](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/job/154141214000): translation-increment RMSE 0.014893 / 0.014964 / 0.007543 / 0.007676 m; mean 3D position NEES 20320.6045 / 15170.9638 / 4.6556 / 3.9912; accepted visual updates 3537 / 3537 / 1769 / 1769. Other exact results are retained in the adjacent JSON records. Structureless fixed has the lowest ATE on three sequences, structureless adaptive on MH_01. No claim of superiority over external estimators.

## Cross-environment calibration

[Original JSON artifact 17092673390](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/artifacts/17092673390), [analysis job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/job/154145566797). Fit on V1_01/V1_02 and evaluate on MH_01/MH_04. Macro average of per-recording coverage at nominal 95%; descriptive, not a coverage guarantee.

| Method | Covariance multiplier | Unscaled coverage | Scaled coverage | MH_01 scaled | MH_04 scaled |
|---|---:|---:|---:|---:|---:|
| fixed | 5143.0480 | 0.043411 | 0.799770 | 0.810627 | 0.788913 |
| adaptive | 3110.6261 | 0.044949 | 0.780981 | 0.801300 | 0.760661 |
| pixel_fixed | 1.967845 | 0.662733 | 0.873481 | 0.862634 | 0.884328 |
| pixel_adaptive | 1.626950 | 0.694190 | 0.832931 | 0.833239 | 0.832623 |

All fall below 0.95 on evaluation. Covariance scaling does not change ATE or correct estimator bias. Only two evaluation recordings; no frame-independent confidence intervals.

## Real KITTI stereo VO + Velodyne endpoint-voxel pilot

[Original JSON artifact 17094415144](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/artifacts/17094415144), [job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767/job/154141213892). Three 60-frame real synchronized prefixes, calibration drive 0005 and evaluation drives 0014/0052. VO only, not VIO; OXTS-transformed same scans are the reference, not an independently surveyed occupancy map. Empirical endpoint-score multiplier 24.146958691875565; actual evaluation coverage 0.40 and 1.00 (macro 0.70 versus nominal 0.95). VO ATE 18.306605 and 5.007530 m, 59 accepted visual updates per drive. At thresholds 0.5, 1, 2 m hard spatial gate admits zero scans on both drives.

| Drive | Method | Threshold (m) | Scans admitted | Hit IoU | Hit completeness |
|---|---|---:|---:|---:|---:|
| 0014 | always | n/a | 60 | 0.138852 | 0.443603 |
| 0014 | spatial | 10 | 19 | 0.236385 | 0.345280 |
| 0014 | weighted | 10 | 60 | 0.187180 | 0.411917 |
| 0052 | always | n/a | 60 | 0.171316 | 0.390156 |
| 0052 | spatial | 10 | 21 | 0.167924 | 0.274610 |
| 0052 | weighted | 10 | 60 | 0.180418 | 0.372004 |

10 m is one of the predefined descriptive sweep values, not a selected operating threshold. Full sweep and per-scan diagnostics are in the artifact. No consistent hard-gating superiority, useful calibrated protection level, free-space metric or verified recovery established. Rejecting everything is not a mapping success. These recordings are now examined development data, not pristine final test sets.

## Next experimental gates

OpenVINS external workflow merged in PR #49; KISS-ICP comparison is a separate running experiment. Before any claim, audit their results, matched common support, initialization differences and external method configurations. Evaluate on new untouched environments, strong LiDAR-only baselines, independent reference geometry, real historical pose correction and full occupancy. Do not select thresholds on the above evaluation drives and then report them as independent held-out evidence.
