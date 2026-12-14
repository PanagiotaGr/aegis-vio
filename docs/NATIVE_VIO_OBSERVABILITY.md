# Native visual observability and gated SLAM navigation

## Motivation and recorded baseline

Native stress suite [run 49294350949](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49294350949) completed all nine captures. The following are measured visual updates, mean risk, and nonzero commands, not invented trajectories:

| Scenario | Backend | Updates | Mean risk | Nonzero commands |
|---|---|---:|---:|---:|
| nominal | structureless | 40 | .525 | 175 |
| imu_noise | structureless | 33 | .591 | 144 |
| feature_dropout | structureless | 21 | .724 | 93 |
| blur | structureless | 15 | .818 | 69 |
| low_light | structureless | 2 | .970 | 11 |
| feature_poor | structureless | 0 | 1 | 0 |
| mixed | structureless | 0 | 1 | 0 |
| nominal | chained | 108 | .263 | 233 |
| mixed | chained | 0 | 1 | 0 |

All nine sampled high-risk guard checks passed. This is not a claim of accurate odometry, successful Nav2 goals, or certified safety. The native dynamic baseline achieved goal error .1782 m and minimum sampled clearance .2221 m with wheel odometry and LiDAR guard, VIO health requirement off. The guarded variant timed out.

## New ablation

The scene generator adds 568 deterministic visual-only elements to existing wall and box surfaces (seed 37); sensor poses, collision geometry, joints, masses and plugins are unchanged. GPU LiDAR can see visual surfaces, so even thin visual additions can slightly change scan returns. The new scene is a development environment, not evidence of generalization or a physical robot. The original geometry and scene remain available as baseline. No ground truth or known landmarks are passed to the estimator.

Per-frame diagnostic counters include left/right keypoints, descriptor ratio matches, epipolar-filtered matches and valid triangulated landmarks. These are published and recorded alongside VIO updates, commands, maps and ground truth. The CSV timestamps are receipt times, not sensor timestamps. Risk policy, safety gate thresholds and goal acceptance are unchanged. The frontend algorithm is unchanged. The ablation compares baseline and enriched ground backend, then enriched structureless backend and wheel/VIO-only odometry with static/dynamic obstacles. The wheel-only dynamic comparison keeps LiDAR guard on but VIO health optional. All experiments retain native sensor recordings, generated world and SHA256, logs and reports; success requires the existing goal and clearance checks. No new outcome is claimed until CI completes.

## Reproduce

```bash
bash scripts/run_slam_navigation.sh wheel true ground baseline
bash scripts/run_slam_navigation.sh wheel true ground enriched
bash scripts/run_slam_navigation.sh wheel true structureless enriched
bash scripts/run_slam_navigation.sh vio true structureless enriched
bash scripts/run_dynamic_navigation.sh wheel false structureless enriched
bash scripts/run_dynamic_navigation.sh wheel true structureless enriched
bash scripts/run_dynamic_navigation.sh vio true structureless enriched
```

The enriched environment intentionally improves visual observability; this is a controlled intervention, not an algorithmic robustness claim. Real-world EuRoC evaluation remains separate.
