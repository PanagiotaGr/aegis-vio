# Native SLAM navigation and calibrated DDS evidence (2026-12-14)

## Verified native runs

- [ROS2 DDS replay](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49289748065/job/151653769326): EuRoC V1_02_medium, 16701 IMU and 1671 images per camera received, 1571 pairs processed, 784 accepted visual updates, unaligned ATE RMSE 0.43236782021099573 m, translation-increment RMSE 0.007465464340498264 m. Half-speed playback, one reference initialization, no ongoing GT correction. No claim of live real-time throughput.
- [SLAM baseline](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49289919843/job/151654369818): wheel odometry, VIO gate off, live SLAM Toolbox mapping, NavigateToPose status 4, goal error 0.15886901106076975 m, sampled box clearance 0.33329187975337826 m, planned box clearance 0.13390473511038936 m, 552 nonzero commands, 11409 free and 542 occupied cells. The physical-turn preflight passed. This is native simulation, not physical hardware.
- [SLAM wheel with VIO gate](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49289919843/job/151654369114): action timed out, zero nonzero commands, goal error 2.2 m.
- [SLAM VIO-only odometry with gate](https://github.com/PanagiotaGr/aegis-vio/actions/runs/49289919843/job/151654369815): readiness timeout, no map, no nonzero commands, goal error 2.2 m.

## Synchronization hypothesis and change

The native estimator intentionally processes events behind an IMU watermark of 150 ms. SLAM Toolbox's scan message filter previously had queue size 1. This combination can discard scans before their corresponding TF becomes available; it is a hypothesis, not a confirmed root cause of the readiness timeout.

The new relay preserves the immediate /scan topic for the independent LiDAR safety watchdog and Nav2 costmaps. SLAM Toolbox receives /scan_slam, identical to /scan in wheel mode, but timestamp-buffered in VIO mode. No timestamps are overwritten and no wheel/GT fallback is used. A scan is released only when the latest published odom transform reaches its stamp and its age is below 500 ms. The queue is bounded to 20 scans and 2 seconds of timestamp span. The SLAM message-filter queue is increased to 10, and both topics are recorded in MCAP. The actual TF transport ordering remains asynchronous; native CI is required to establish improvement.

The diagnostics log includes scan queue/drop/forward counts, estimate timestamp lag, age of last accepted visual update, covariance trace, and innovation. No risk-score formula, acceptance threshold, or command watchdog threshold is changed. Unit and native CI must validate the patch; successful readiness does not establish safe goal navigation.
