# Integration backlog (not implemented in the live stack)

1. Audit existing AEGIS ESKF covariance convention (15D error state, attitude tangent, pose frame); validate Jacobians and transform covariance into LiDAR frame. Freeze timestamped pose/health/covariance contract and record sensor extrinsics.
2. Review existing scan_sync.py and draft PR #46 (health-gated scan admission). Resolve overlap; do not merge or alter that PR as part of this workspace.
3. Build offline MCAP replay adapter for odometry, raw LiDAR, health, independent reference and historical corrections. Verify exact timestamp, no future information in online decisions, and bounded memory. Separate online and delayed evaluation.
4. Implement occupancy ray model, map reference comparison, soft uncertainty baseline and map rebuild. Use a separate experimental mapping topic; never gate raw collision-avoidance LiDAR. SLAM Toolbox may not accept historical scans safely; use offline map rebuilding or a supported backend, not timestamp rewriting.
5. Build OpenVINS adapter and matched EuRoC/TUM-VI replay. Evaluate calibration on separate recordings; inspect failure modes and observability.
6. Implement fault injection offline (blur, blackout, texture loss, dynamic features, IMU bias/gaps, timestamp offsets), then native Gazebo variants. Evaluate multiclass fault diagnosis including unknown/mixed class.
7. Design recovery policy with stop/retreat/information-gain actions, independent obstacle checks, hysteresis, timeouts, verified historical corrections, and explicit abstention. Compare against stop and retreat; no proof of safety.
8. Native simulation in independent worlds, followed by physical robot only with appropriate lab supervision, emergency stop and independent safety review.

Each milestone requires a manifest, tests, reproducible command and preserved failures before making a claim.
