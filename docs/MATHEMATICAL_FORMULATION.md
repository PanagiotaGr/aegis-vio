# Mathematical Formulation

AEGIS-VIO studies whether a visual-inertial estimator can report not only motion, but also when its estimate is unsafe for downstream navigation. This document states the current formulation and distinguishes implemented pieces from planned research extensions.

## Nominal and error state

The nominal robot state is

```math
x = \{p_{WB}, v_{WB}, q_{WB}, b_g, b_a\},
```

where `p_WB ∈ R^3` is body position in the world frame, `v_WB ∈ R^3` is velocity, `q_WB ∈ SO(3)` is represented by a unit quaternion, and `b_g,b_a ∈ R^3` are gyroscope and accelerometer biases. The EKF covariance is associated with the 15D error state

```math
\delta x = [\delta p, \delta v, \delta \theta, \delta b_g, \delta b_a]^T,
\qquad P \in \mathbb{R}^{15 \times 15}.
```

The implemented state container stores this nominal state and covariance. Quaternion normalization is enforced after construction and correction injection.

## IMU propagation

Bias-corrected IMU measurements are

```math
\omega = \omega_m - b_g - n_g, \qquad a = a_m - b_a - n_a,
```

with white noise terms `n_g,n_a` and random-walk bias noise. In continuous time,

```math
\dot p = v, \qquad
\dot v = R(q)a + g, \qquad
\dot q = \frac{1}{2}\Omega(\omega)q.
```

The current implementation uses a compact discrete propagation suitable for testing covariance growth and risk behavior. The covariance propagation is

```math
P_{k+1} = F_k P_k F_k^T + G_k Q_k G_k^T.
```

Implemented: covariance propagation, bias coupling, PSD stabilization, quaternion normalization. Limitation: the current propagation is a research scaffold and does not yet include a complete Lie-theoretic preintegration model.

## Visual measurement model

A generic visual residual is

```math
r_k = z_k - h(x_k), \qquad r_k \sim \mathcal{N}(0, S_k),
```

with Jacobian `H_k`, measurement covariance `R_k`, innovation covariance

```math
S_k = H_k P_k H_k^T + R_k,
```

and Kalman gain

```math
K_k = P_k H_k^T S_k^{-1}.
```

The EKF covariance is updated with the Joseph form

```math
P^+ = (I-KH)P(I-KH)^T + KRK^T,
```

which is numerically safer than the simplified update. Implemented: a linear position-like visual residual for exercising consistency and risk. Prototype limitation: this is not a full reprojection, MSCKF, OKVIS, OpenVINS, or factor-graph visual backend.

## Vision quality and adaptive measurement noise

The visual front-end summarizes tracking with

```math
q^{vision}_k = f(N_{features}, \bar a_{track}, s_{spatial}, r_{inlier}, q_{blur}, q_{brightness}) \in [0,1].
```

The adaptive visual covariance scaffold uses

```math
R_k = R_0 \left(1 + \lambda(1-q^{vision}_k)\right),
```

so degraded images produce less confident visual updates. This is implemented as a deterministic heuristic; calibration on real data is planned.

## Consistency metrics

When ground truth or a trusted reference is available, NEES is

```math
NEES_k = e_k^T P_k^{-1} e_k.
```

For innovations, NIS is

```math
NIS_k = r_k^T S_k^{-1} r_k.
```

AEGIS-VIO also exposes trace, log determinant, and an entropy proxy. These metrics should be interpreted as diagnostics, not proof of safety.

## Navigation risk score

The normalized risk score is

```math
\rho_k = clip(0.45\,c(P_k) + 0.35\,(1-q^{vision}_k) + 0.20\,i(NIS_k), 0, 1),
```

where `c(P)` is a bounded covariance-growth term and `i(NIS)` is a bounded innovation inconsistency term. A planner may use thresholds

```math
\rho_k < \rho_{slow}: normal, \qquad
\rho_{slow} \le \rho_k < \rho_{halt}: slow/increase margin, \qquad
\rho_k \ge \rho_{halt}: halt/request relocalization.
```

Pose alone is insufficient for safe autonomy because a robot can publish plausible poses under blur, low light, or feature dropout while covariance and innovations indicate growing inconsistency. A safe robot should slow down, increase safety margin, halt, or request relocalization when estimator risk exceeds a calibrated navigation threshold.

## Evidence status

- Implemented: state container, quaternion handling, EKF propagation/update scaffold, visual quality score, risk score, synthetic degradation generator, ATE/RPE/detection metrics.
- Prototype: visual residual model, ROS2 integration, planner interface.
- Planned: full reprojection backend, real dataset evaluation, statistically calibrated thresholds, risk-aware local planner integration.
