# Real-data results — 2026-12-14

All values below were retrieved from actual GitHub Actions job reports. Full
machine-readable reports and acquisition provenance are in
[real_data_results_2026_12_14.json](real_data_results_2026_12_14.json).

## EuRoC stereo-inertial development pilot

[Source run 49258825804](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49258825804)
passed on V1_02_medium with 100 skipped pairs and 600 evaluated pairs.
Ground-truth initial pose/velocity, zero biases, no fitted alignment.
Structureless adaptive ATE 0.131961 m vs chained adaptive 1.921650 m.
Do not infer held-out or full-sequence superiority.

## Full room-1 replay, covariance and prediction

[Run 49259571620](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49259571620)
completed the three sequence replays and calibration/prediction job.

| Sequence | Pairs | Fixed ATE (m) | Adaptive ATE (m) |
|---|---:|---:|---:|
| V1_01_easy | 2771 | 3.916 | 3.927 |
| V1_02_medium | 1571 | 5.830 | 4.456 |
| V1_03_difficult | 1994 | 100.976 | 107.128 |

Calibration on V1_01_easy required covariance inflation factors
6476.43 and 4121.03.
On held-out V1_03_difficult, 95% ellipsoid coverage increased from
0.80% and 1.10% to 100% for both. All other evaluated scaled coverage
levels also reached 100%: overconservative post-hoc uncertainty, with
unchanged trajectories. Same-room sequences and correlated frames limit
generalization.

The relative-drift predictor trains on V1_02, calibrates on V1_01 and tests
on V1_03. Test recall 94.75%,
FPR 100%, ROC AUC 0.748.
There are 1,962 positives and only 12 negatives in the test set;
high precision is misleading under extreme class imbalance. The model
is not suitable for deployment as a safety classifier.

## Native Gazebo

[Three-backend live matrix 49270834016](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49270834016)
passed all jobs. Separate closed-loop runs, not paired identical inputs:

| Backend | ATE (m) | Wheel displacement RMSE (m) | Visual updates |
|---|---:|---:|---:|
| structureless | 4.051 | 0.035 | 13 |
| chained | 6.842 | 0.038 | 47 |
| ground | 2.664 | 0.038 | 39 |

[Native external-camera video run 49271001193](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49271001193)
passed recording and publishing; actual simulator camera MP4/GIF and
report are under assets/readme. The camera experiment is a command-guard
smoke test, not successful Nav2 navigation.

## Nav2

[Run 49271189108](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49271189108)
after the LiDAR height-bound fix generated 117 path poses with minimum
sampled planned clearance +0.0654 m, compared with -0.430 m in the prior
run. The controller aborted for lack of progress, final goal error
1.990 m; sampled actual clearance +0.452 m. PR #26 remains open.
No continuous collision-free or goal-success claim.
