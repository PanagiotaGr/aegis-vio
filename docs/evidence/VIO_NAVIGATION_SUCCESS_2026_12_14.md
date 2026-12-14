# First successful native VIO-localized SLAM navigation

Verified [run 49296965288](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288) on 14 December 2026. All trials use native Gazebo physics, live ROS 2 SLAM Toolbox mapping and Nav2. Success means the existing pilot acceptance checks, not certified safety.

| Trial | Goal error (m) | Accepted visual updates | Median triangulated landmarks | Minimum sampled static-box clearance (m) | Result |
|---|---:|---:|---:|---:|---|
| Baseline wheel/ground, guard on | 2.2000 | 0 | 0 | — | timeout |
| Enriched wheel/ground, guard on | .1715 | 280 | 336 | .3323 | pass |
| Enriched wheel/structureless, guard on | .1615 | 157 | 329 | .3370 | pass |
| Enriched VIO-only/structureless, guard on | .1462 | 142 | 363 | .3450 | pass |
| Enriched dynamic wheel/structureless, guard off | .1620 | 251 | 332 | .3207 | pass |
| Enriched dynamic wheel/structureless, guard on | .1686 | 243 | 315.5 | .3243 | pass |
| Enriched dynamic VIO-only/structureless, guard on | 2.2000 | 1 | 530 (2 frames) | .6700 | readiness timeout |

Static VIO-only successful [job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288/job/151678812840) / [original MCAP and CSV artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288/artifacts/16756237187): NavigateToPose status 4, planned sampled static clearance .1282 m, 11436 free cells and 548 occupied cells, 496 nonzero commands. VIO odometry is the only odom source; LiDAR SLAM also estimates map-to-odom. No wheel or ground-truth fallback.

Dynamic wheel with VIO gate [job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288/job/151678813422) / [artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288/artifacts/16757400826): 100% timestamp association, sampled moving clearance .114689 m, obstacle measured displacement 2.851696 m. The dynamic wheel control without VIO gate had .107890 m sampled moving clearance and .162045 m goal error. Single trials are not evidence of statistically significant improvement.

## Dynamic VIO-only failure diagnosis

The original failed [job](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288/job/151678813218) [artifact 16757975034](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49296965288/artifacts/16757975034) was downloaded and inspected. The full launch log explicitly reports "Nonchronological sensor event or excessive IMU gap". The estimator stops advancing at 990000000 ns after two processed stereo pairs and one accepted update. Its raw internal risk remained about .180, but the effective published risk was fail-closed. No nonzero commands were applied. A partial SLAM map exists (4143 free, 167 occupied), but global costmap readiness was not achieved.

Independent inspection of the original uncompressed MCAP message records found 9184 recorded IMU messages, 919 left image messages, and only three distinct estimator odometry timestamps (.79, .84, .99 s); the maximum gap between sorted distinct recorded IMU header timestamps was .080 s, from .45 to .53 s. The recorder and estimator are different DDS subscribers, so this does not prove which samples the estimator received. Subscriber backlog/processing starvation is a plausible cause, not proven.

The patch requests reliable IMU QoS with depth 256 (the recorded bridge advertises reliable), limits OpenCV threads to one, yields between processing batches, caps the event queue, logs received and processed IMU gaps and checks true IMU continuity independently of intervening camera events. A genuinely excessive IMU gap still causes a permanent fail-closed stop. No pose timestamps are fabricated. Risk is forced to 1 if either IMU or state timestamps are missing, future or at least .5 s old, and stale/failed odometry is not republished. The estimator's mathematical update and navigation thresholds are unchanged. Three independent CI repetitions use the same enriched scene, not new randomized environments.

All results are simulated physics in a development environment, not physical hardware or independent test-scene generalization. The new fix and repeatability results remain unverified until native runs complete.
