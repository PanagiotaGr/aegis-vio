# Evaluation protocol

AEGIS-VIO reports trajectory accuracy and uncertainty consistency separately.  This separation is important because a state estimator can be accurate but overconfident, or less accurate but well calibrated.  For safety-aware navigation, the second failure mode is often the more important one.

## Trajectory accuracy

### Absolute Trajectory Error

ATE is reported as the RMSE of the Euclidean position error after optional alignment:

\[
\operatorname{ATE}_{RMSE}=\sqrt{\frac{1}{N}\sum_i \lVert \hat{p}_i - p_i \rVert_2^2}.
\]

For monocular or frame-ambiguous settings, the estimated trajectory is first aligned to ground truth using Umeyama Sim(3).  For metric VIO experiments where scale is observable through the IMU, SE(3)-only alignment should also be reported.

### Relative Pose Error

RPE measures local drift over a fixed temporal or frame interval:

\[
\operatorname{RPE}_{trans}(\Delta)=\sqrt{\frac{1}{N-\Delta}\sum_i
\lVert (\hat{p}_{i+\Delta}-\hat{p}_i) - (p_{i+\Delta}-p_i) \rVert_2^2 }.
\]

AEGIS-VIO reports RPE at multiple intervals so the reader can distinguish short-term tracking instability from long-term drift.

## Uncertainty consistency

### NEES

The Normalized Estimation Error Squared tests whether the state covariance is statistically consistent with the observed error:

\[
\epsilon_i = e_i^T P_i^{-1} e_i.
\]

A well-calibrated estimator should produce NEES values that are compatible with the state dimension under the relevant chi-square confidence interval.

### NIS

The Normalized Innovation Squared applies the same idea to measurement residuals:

\[
\nu_i = r_i^T S_i^{-1} r_i.
\]

NIS is useful for diagnosing whether the visual measurement model is too optimistic under blur, low light, dynamic objects, or feature-poor scenes.

## Robustness reporting

For each dataset sequence and stress-test condition, report:

| Category | Metric |
| --- | --- |
| Accuracy | ATE RMSE, RPE RMSE |
| Calibration | NEES mean, NIS mean, percentage inside chi-square interval |
| Front-end robustness | tracked feature count, tracking failure rate, inlier ratio |
| Compute | runtime per frame, FPS |
| Navigation consequence | risk state distribution, halt/recovery events |

## Minimum table for papers and lab review

| Sequence | Method | ATE ↓ | RPE ↓ | NEES ↓ | NIS ↓ | Failure rate ↓ | FPS ↑ |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| EuRoC MH_01 | AEGIS-VIO | TBD | TBD | TBD | TBD | TBD | TBD |
| EuRoC MH_01 | baseline EKF | TBD | TBD | TBD | TBD | TBD | TBD |

## Ablation studies

The core ablation should isolate the research contribution:

1. constant visual measurement noise,
2. quality-modulated measurement noise,
3. quality + uncertainty-aware risk state,
4. quality + risk state + active recovery behavior.

The project should not claim robustness only from qualitative plots.  Each claim should be tied to one quantitative metric and one stress-test condition.
