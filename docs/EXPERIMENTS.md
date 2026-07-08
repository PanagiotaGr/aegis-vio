# Experiment Registry

This registry separates implemented synthetic checks from pending dataset benchmarks. No result should be promoted to the README or paper notes unless its artifacts are committed under `results/`.

| Experiment | Config | Status | Purpose |
|---|---|---|---|
| Synthetic nominal | `configs/synthetic_nominal.yaml` | Prototype | Sanity-check propagation, visual update, risk, and plotting. |
| Synthetic blur | `configs/synthetic_blur.yaml` | Prototype | Test whether visual quality decreases and risk increases during blur. |
| Synthetic low light | `configs/synthetic_low_light.yaml` | Prototype | Test brightness/feature-count degradation behaviour. |
| Synthetic feature dropout | `configs/synthetic_feature_dropout.yaml` | Prototype | Test risk response to loss of visual constraints. |
| Synthetic aggressive motion | `configs/synthetic_aggressive_motion.yaml` | Prototype | Stress IMU propagation and innovation consistency. |
| High IMU noise | `configs/synthetic_high_imu_noise.yaml` | Planned | Quantify covariance growth and NEES/NIS consistency under sensor noise. |
| EuRoC MH_01_easy | `configs/euroc_mh01.yaml` | Pending | Dataset-backed nominal VIO evaluation. |
| EuRoC MH_04_difficult | `configs/euroc_mh04.yaml` | Pending | Dataset-backed robustness evaluation. |
| Adaptive vs fixed noise | `configs/adaptive_vs_fixed_noise.yaml` | Pending | Compare fixed visual noise to vision-quality-adaptive noise. |
| Risk threshold sensitivity | `configs/risk_threshold_sensitivity.yaml` | Pending | Measure false alarm and missed detection trade-offs. |

## Required metrics

- ATE and RPE when ground truth is available.
- NEES and NIS for estimator consistency.
- Covariance trace/log determinant for uncertainty growth.
- Vision quality, feature count, inlier ratio, and track age.
- Risk score, risk state, slow-down / halt decisions.
- Failure detection precision/recall, false alarm rate, and time-to-detection when degradation labels exist.

## Reporting rule

Use `Pending` rather than a numeric cell whenever the run has not been executed and committed. This avoids fabricating benchmark performance.
