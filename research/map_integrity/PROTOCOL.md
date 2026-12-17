# Experimental protocol (proposal, freeze before held-out runs)

H1: At comparable map completeness, calibrated spatial gating reduces false occupied cells versus always-integrate and health-only gating.
H2: Bounded quarantine plus independently verified historical-pose reintegration improves completeness versus irreversible rejection without increasing false occupied/free cells.
H3: Cross-environment calibration maintains useful selective coverage, or fails transparently under shift.
H4 (secondary): active recovery reduces time to sustained verified health versus stop/retreat without degrading clearance or mission success.

## Data and splits
Synthetic: development, calibration and held-out seeds disjoint. Gazebo: split by world, fault schedule and seed, never neighboring frames. Freeze configuration after development and calibration, before held-out tests. EuRoC and TUM-VI support pose-only evaluation; do not claim LiDAR map quality from them. Newer College stereo/LiDAR/IMU and Hilti-Oxford 2022 are candidate real multimodal datasets; verify availability, extrinsics, frame and clock conventions, reference accuracy and license. Evaluate planar projections only when physically justified; otherwise use SE(3) extension. Ground truth only for evaluation and explicitly labeled oracle controls, never online verification.

## Baselines
A always integrate; B health-only hard gate; C spatial hard gate; D uncertainty-weighted mapping; E quarantine + verified historical correction; F oracle pose (upper reference only); G full pose-graph map rebuild when supported. Compare identical logs, initial conditions, sensor preprocessing, map resolution and sensor model. For closed-loop runs use matched scenario seeds, not claims of identical trajectories. Compare VIO backends including OpenVINS separately.

## Outcomes and analysis
Primary: map false occupied/free area and completeness (common reference support), report IoU plus precision/recall, risk-coverage curve, retained scan fraction and latency. Secondary: ATE/RPE, NEES/NIS, calibration coverage, detection AUPRC/FPR/delay, recovery success/time, mission success, clearance, CPU/memory, expired/dropped/incorrectly admitted scans. Include unknown cells and unmapped area; a blank map is not a success. Reference geometry must be independent of evaluated estimator. Analyze paired differences per independent recording/world/seed, report distributions and bootstrap over independent runs where sample size allows. Predefine primary metric and effect size with pilot variance; no per-frame p-values or post hoc threshold tuning on test. Include failures, negative outcomes and missing logs.

Proposed stress matrix: blur, occlusion, low texture, dynamic objects, IMU bias/gaps, time offsets, wheel slip, combinations and nominal. Freeze severity levels, temporal windows and random seeds. Validate fault injection affects only intended sensors. Record revision, command, package versions, machine, clocks, frames, initial truth use, thresholds, calibration/test manifest, logs and failure codes.

Acceptance: software invariants and paired replay pass first; then show useful improvement at matched coverage against strong baselines across independent environments with uncertainty intervals. No physical deployment, safety claim or conference submission solely on synthetic results.
