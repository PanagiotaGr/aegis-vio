# Paired ESKF synthetic validation

Run from the repository root:

```bash
pip install -e '.[dev]'
python scripts/run_paired_eskf.py --seeds 7 11 23 --output-dir results/paired_eskf
pytest -q tests/test_eskf_physics.py tests/test_paired_eskf.py
```

This experiment compares fixed measurement covariance with quality-conditioned
covariance in the same 15D ESKF, using identical seeded IMU noise and synthetic
position observations. It includes a high-observation-noise interval and an
observation dropout interval. It does not simulate images, feature geometry,
closed-loop robot dynamics or relocalization; it is not a public-dataset VIO
benchmark. Quality is a known scenario input, not a learned predictor.

Each run exports matched CSVs, position covariance, pre-update 3D NIS when an
observation exists, marginal 3D position NEES, an uncalibrated risk score and
command recommendations. ATE is unaligned (shared world frame); translation
increment error is not full SE(3) RPE. NEES/NIS are diagnostics, not calibration
proof; initialization is known and the samples are temporally dependent.
No assumption of adaptive superiority is made. Risk commands do not influence
the trajectory, so halt counts cannot establish navigation safety.

The manifest records each seed, sample period, length, revision, tracked
worktree status and package versions. Report paired per-seed metrics rather
than selecting favorable runs. Use independent calibration and test sequences
before claiming statistical reliability or predictive performance.

## Next evidence gates

- Actual stereo/monocular camera geometry, calibrated extrinsics and synchronized IMU.
- Dataset runs on held-out EuRoC and TUM-VI sequences with explicit alignment.
- Error-defined failure labels, temporally held-out calibration and prediction evaluation.
- Closed-loop navigation, recovery and ROS 2 bag replay with command latency.
- Hardware testing only after simulation and dataset evidence, with separate safety controls.
