# Verified real EuRoC development replay

Source: [GitHub Actions run 49255423411](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49255423411), [original derived artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49255423411/artifacts/16735906076).
The accompanying JSON is the manifest recovered from the successful job log.
Dataset: V1_02_medium, 600 stereo pairs after skipping 100 common pairs.
Ground truth initializes pose and velocity at the first frame; subsequent truth is offline only. No fitted alignment.

| Metric | Fixed | Adaptive |
|---|---:|---:|
| ate_rmse_m_unaligned | 1.9159343103886686 | 1.9221432850963465 |
| translation_increment_rmse_m | 0.02386345734708884 | 0.024000953682553342 |
| ground_truth_path_length_m | 31.420093866423173 | 31.420093866423173 |
| ground_truth_pairs | 600 | 600 |
| camera_pairs | 600 | 600 |
| visual_updates | 599 | 599 |
| visual_update_fraction | 0.9983333333333333 | 0.9983333333333333 |
| mean_position_nees_3d | 2571.6340600424405 | 1711.2891630225395 |
| mean_nis_3d | 3.172717884530206 | 2.0681449019912193 |

The adaptive method has a slightly higher ATE on this real development subset.
This is a negative result for the current adaptive heuristic, not evidence that
uncertainty adaptation improves real-world accuracy. The stereo-VO position
observations are correlated; the current ESKF does not model this correlation.
No held-out evaluation or tightly coupled VIO claim is made. Raw dataset files
remain outside Git. Artifact availability is subject to GitHub retention.
