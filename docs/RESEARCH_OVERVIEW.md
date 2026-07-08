# Research Overview

## Question

How can a visual-inertial odometry system estimate not only robot motion, but also when its own state estimate has become unsafe or unreliable?

## Hypothesis

Estimator uncertainty, innovation consistency, and visual-front-end degradation provide useful early-warning signals for risk-aware navigation. A robot should not treat all pose outputs equally: the same pose estimate can be acceptable at low speed in open space and unsafe during aggressive motion near obstacles.

## Scope

AEGIS-VIO is a research prototype for uncertainty-aware VIO, not a state-of-the-art benchmark claim. The repository is organized to make future MSc/PhD-level extensions reproducible: configs define experiments, modules implement estimator/uncertainty/navigation logic, and results must be generated from code.

## Contributions currently implemented

- Nominal VIO state container and quaternion utilities.
- Error-state EKF scaffold with IMU propagation, covariance propagation, Joseph visual update, and PSD stabilization.
- Visual-front-end quality score and adaptive measurement-noise heuristic.
- Uncertainty metrics: covariance trace/log-det, entropy proxy, NEES, NIS, normalized risk score.
- Risk-aware navigation command scaffold: normal, cautious, halt/relocalization request.
- Deterministic synthetic degradation generator.
- ATE/RPE and failure-detection metric implementations.

## Prototype components

- Linear visual position-like residual used for diagnostic development.
- ROS2 launch/parameter scaffold pending validation in a ROS2 workspace.
- Dataset commands and loaders pending full benchmark verification.

## Explicit limitations

- The visual update is not a full feature reprojection backend.
- No EuRoC, TUM-VI, KITTI, or ROS2 bag benchmark numbers are claimed.
- Risk thresholds are uncalibrated and must not be treated as safety guarantees.
- The simulator is useful for software validation and visualization, not for claiming real-world performance.

## Scientific next steps

1. Implement a multi-state visual update or factor-graph reprojection backend.
2. Add dataset loaders and exact experiment manifests for EuRoC, TUM-VI, and KITTI.
3. Calibrate risk scores against degradation labels and divergence events.
4. Compare fixed-noise, adaptive-noise, and risk-aware variants with identical seeds.
5. Connect risk to local planning, active relocalization, and safe stop behavior.
