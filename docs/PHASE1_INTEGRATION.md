# AEGIS-VIO: next research milestone

This branch adds descriptive sequence-balanced NEES/coverage diagnostics for a frozen covariance scale and explicitly disjoint sequence identifiers. It does not fit a new model, verify dataset provenance, or establish calibration.

- Freeze an estimator and health-score contract; record source clock, pose frame, covariance units and failure state.
- Compare a reference estimator (e.g. OpenVINS) and the existing backends on identical sensor logs, with identical initialization and alignment protocol.
- Separate fitting, threshold selection and evaluation by recording/environment, not neighboring frames. Report per-sequence and macro coverage, accuracy and failure rates; do not infer confidence intervals from correlated frames.
- Predefine visual dropout, blur, low-texture and IMU-gap stress conditions, including all failed runs.
- Export timestamped pose-health diagnostics for offline planner replay before any live integration.
- Advance native recovery tests only after estimator quality and timing acceptance criteria are frozen.

No physical-robot safety or new benchmark result is claimed.
