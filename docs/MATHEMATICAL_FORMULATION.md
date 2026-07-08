# Mathematical Formulation

AEGIS-VIO studies whether a visual-inertial estimator can report not only motion, but also when its estimate is unsafe for downstream navigation.

The nominal robot state is

```math
x = \{p_{WB}, v_{WB}, q_{WB}, b_g, b_a\},
```

where `p` is position, `v` velocity, `q` orientation, and `b_g,b_a` are IMU biases. The EKF covariance is associated with the 15D error state

```math
\delta x = [\delta p, \delta v, \delta \theta, \delta b_g, \delta b_a]^T,
\quad P \in \mathbb{R}^{15 \times 15}.
```

IMU propagation uses bias-corrected measurements

```math
\omega = \omega_m - b_g - n_g, \qquad a = a_m - b_a - n_a,
```

with process noise `Q`. Linearized covariance propagation is

```math
P_{k+1} = F_k P_k F_k^T + G_k Q_k G_k^T.
```

For a visual residual `r_k = z_k - h(x_k)`, the innovation covariance and Kalman gain are

```math
S_k = H_k P_k H_k^T + R_k, \qquad K_k = P_k H_k^T S_k^{-1}.
```

The prototype implements a linear position-like visual update to exercise uncertainty propagation and consistency diagnostics. A full MSCKF, reprojection-error, or factor-graph backend is planned.

Consistency metrics are

```math
NEES = e^T P^{-1} e, \qquad NIS = r^T S^{-1} r.
```

The uncertainty risk score combines covariance growth, innovation consistency, and visual-front-end quality:

```math
\rho_k = f(\operatorname{tr}(P_k), NIS_k, q^{vision}_k) \in [0,1].
```

Pose alone is insufficient for safe autonomy because a robot can publish plausible poses under blur, low light, or feature dropout while covariance and innovations indicate growing inconsistency. A safe robot should slow down, increase safety margin, or halt when estimator risk exceeds a navigation threshold.
