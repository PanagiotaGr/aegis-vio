# Research Overview

**Question:** How can a visual-inertial odometry system estimate not only robot motion, but also when its own state estimate has become unsafe or unreliable?

AEGIS-VIO is an uncertainty-aware VIO research prototype. It connects an error-state EKF, visual quality assessment, consistency diagnostics, and risk-aware navigation commands. Current results are scaffolds and synthetic smoke tests unless a dataset-backed result is explicitly committed under `results/` with its configuration.

## Implemented

- 15D error-state EKF scaffold with IMU propagation and Joseph-form visual update.
- Covariance trace, log-det, entropy proxy, NEES, NIS, and normalized risk score.
- Visual quality score and adaptive measurement covariance.
- Risk-aware command policy: normal, cautious, halt.
- Deterministic synthetic trajectory generator and unit tests.

## Prototype

- Visual update currently uses a position-like residual for diagnostic development.
- ROS2 integration is treated as a scaffold unless verified on a live ROS2 workspace.
- Public dataset commands are documented but benchmark values are pending.

## Planned

- Full visual-inertial multi-state constraint or factor-graph backend.
- Dataset-backed EuRoC, TUM-VI, and KITTI evaluations.
- Risk calibration, ablations, and failure-detection benchmarking.
