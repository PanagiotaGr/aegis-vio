# Verified native Nav2 goal-navigation evidence — 2026-12-14

Reports below were read from completed GitHub Actions job logs, not inferred from workflow badges.

| Run / job | Localization | Goal error (m) | Minimum sampled box clearance (m) | Minimum sampled plan clearance (m) | Scan messages |
|---|---|---:|---:|---:|---:|
| [49276578519 / 151608191808](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49276578519/job/151608191808) | wheel odometry, known map | 0.2820247637 | 0.2933173816 | 0.2723983760 | 323 |
| [49276578519 / 151608192283](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49276578519/job/151608192283) | AMCL, LiDAR, known map | 0.1754348427 | 0.3397663277 | 0.2907095896 | 325 |
| [49275573948 / 151604734149](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49275573948/job/151604734149) | AMCL, LiDAR, known map; desktop | 0.1611325104 | 0.3309558899 | 0.2823533372 | 315 |

All three reported NavigateToPose action status 4 (SUCCEEDED), passed=true, and require_vio=false. Physical turn preflight passed. The first two use main revision 599daaf35417741542f7f83298d997824a732868; the desktop run uses bb20cd70f226b957f02fe52ab6aecc6e45156dea.

[Desktop recording and raw report](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49275573948/artifacts/16744592091) (actual X11 Gazebo and RViz capture, 533 frames at 12 FPS).
[Wheel baseline artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49276578519/artifacts/16746241086).
[AMCL baseline artifact](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49276578519/artifacts/16746770601).

## Next experiments (not results)

The expanded Nav2 matrix separately tests wheel and AMCL localization with the VIO guard disabled and enabled. The goal, obstacle, safety thresholds and original acceptance criteria remain unchanged. VIO risk and accepted-update counts are logged; the enabled condition additionally requires observed risk traffic and at least one visual update. Failures are retained as artifacts and must not be relabeled as successes. The new EuRoC workflow evaluates the remaining full Vicon Room 1 sequences after the fixed startup skip, including the structureless backend, with raw archive provenance. These same-room sequences have already been examined in earlier research and are not an independent held-out validation of the new method.

No claims of VIO-based localization in Nav2, physical robot operation, SLAM, continuous collision-free motion or safety certification follow from these runs. AMCL/wheel pose supplies navigation; VIO is a separate health gate. Sampled geometric clearance is not contact sensing. No new run has been certified by this document.
