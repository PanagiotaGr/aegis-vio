# Real-data domain adaptation and external baseline audit — 2026-12-17

## KISS-ICP: completed actual KITTI comparison

[Successful run 50006005449](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50006005449), [JSON artifact 17094237937](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50006005449/artifacts/17094237937), source revision 8472a867e3d1114693cee4da37d47ce8f9e7374d. KISS-ICP 1.2.3, deskew disabled, 60 real synchronized frames per drive, calibration 0005, evaluation 0014/0052. No synthetic measurements or reference corrections in admission. Reference endpoint voxels use same scans transformed by OXTS, not independent occupancy survey.

| Drive | VO ATE m | KISS-ICP ATE m | VO all IoU | LiDAR all IoU | Delayed IoU at 0.5 m | LiDAR completeness | Delayed completeness |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0014 | 18.306605 | 0.196487 | .138852 | .586708 | .567912 | .727812 | .688186 |
| 0052 | 5.007530 | 0.423960 | .171316 | .676958 | .677802 | .803700 | .805097 |

At the 0.5 m threshold delayed policy admits 55 of 60 scans on each evaluation drive, with 55 and 52 delayed recoveries. LiDAR-only admits all 60. Calibrated disagreement-score macro coverage is 20% (36.67%, 3.33%), far below nominal 95%; no reliable bound. LiDAR-only dominates most sweep comparisons. No general map improvement or independent verified recovery claim. The five-frame backward check shares LiDAR measurements and forward anchor. Preserve all thresholds in artifact; 0.5 m shown as an existing sweep point, not selected operating threshold.

## Label-free online retention adaptation: actual local replay-CSV analysis

Original real EuRoC CSV artifacts from [run 50005305767](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50005305767); see REAL_HEALTH_STUDY.md for the four artifact IDs and provenance. Same frozen ridge fit on V1_01/V1_02; evaluate MH_01/MH_04. For each evaluated prefix, check contiguous original timestamps. Compute thresholds using strictly past 10 seconds of scores, initial source 80th percentile until five seconds of history, optional cap at source 95th percentile. No evaluation ground truth used in threshold adaptation. Target labels measure >0.1 m displacement error over next 1 s. The target retention is a heuristic objective, not guaranteed risk control. All recordings were previously inspected; analysis is exploratory.

| Backend / sequence | Fixed ridge retained % | Fixed retained event % | Rolling retained % | Rolling retained event % | Capped retained % | Capped retained event % |
|---|---:|---:|---:|---:|---:|---:|
| pixel_fixed MH_01 | 21.75 | 0.00 | 65.75 | 23.52 | 13.70 | 0.00 |
| pixel_fixed MH_04 | 21.50 | 9.02 | 63.31 | 38.72 | 15.84 | 5.78 |
| pixel_adaptive MH_01 | 23.51 | 0.24 | 63.99 | 24.26 | 15.63 | 0.00 |
| pixel_adaptive MH_04 | 22.95 | 9.39 | 61.42 | 43.51 | 16.27 | 5.96 |

Rolling current-risk retention: 59.92, 54.85, 58.21, 54.96%; corresponding retained event fractions 26.57, 38.31, 26.27, 43.43%. Unfiltered event prevalence: 25.84, 44.72, 25.78, 51.19%. No fixed operating-point superiority. Unbounded adaptation can normalize sustained degradation; capped adaptation is again very conservative. Do not equate retention with safe coverage. Next research question: selective prediction with independent observable health constraints, new recordings, and matched operating points. No live control changes.

Reproduce: `python -m research.map_integrity.domain_adaptive --root /path/to/recordings --output /tmp/domain_adaptive.json`. Software tests check prefix invariance and cap enforcement.

## OpenVINS build blocker

[Original failed job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50007038636/job/154146977008) failed on missing legacy image_transport/image_transport.h in ROS 2 Jazzy. Apply minimal header compatibility in the pinned checkout based on [upstream PR #500](https://github.com/rpng/open_vins/pull/500); retain patch in new artifacts. No filter math changes. Build and replay still need verification; no numerical OpenVINS result yet.
