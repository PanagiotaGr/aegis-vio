# Native calibrated EuRoC ROS2 replay

This experiment connects the actual EuRoC MCAP (not Gazebo) to a native ROS2 subscriber process over DDS. It uses the real left/right camera intrinsics, distortion, body-camera transforms and IMU noise parameters, rather than the simulated robot calibration. The node accepts only image and IMU measurements; no ground-truth subscription exists.

The first 100 overlapping stereo pairs are skipped for comparison with the earlier offline protocol. A separate preparation command writes one ground-truth initial pose/velocity and expected message counts; no subsequent reference measurements enter the live node. Stereo stamps must match exactly. A chronological per-stream buffer waits for sufficient IMU coverage; reliable QoS and exact expected counts detect lost/extra messages. The bag is played at half speed to reduce compute pressure, so this is not a real-time throughput benchmark. Offline evaluation computes unaligned ATE and translation-increment RMSE from the independent reference after replay.

The node publishes /aegis/odom and /aegis/risk and records the actual estimated trajectory. This dedicated real-data replay node does not replace the Gazebo node or drive a robot. A pass establishes complete message processing with accepted visual updates, not a particular accuracy or autonomous navigation outcome. New results remain unverified until the CI report completes.

See .github/workflows/euroc-ros2-replay.yml for executable reproduction commands. Raw bags are generated on the runner; only derived evidence is uploaded.
