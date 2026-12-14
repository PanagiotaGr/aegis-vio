# Two-pose structureless stereo VIO pilot

This experimental tightly coupled *measurement update* is distinct from the
chained-position baseline. It augments the 15D ESKF with a 6D past pose clone;
propagates the 15x6 cross covariance with the IMU transition; uses anchor
left/right and current left pixel observations for each matched landmark;
and eliminates the unknown 3D point error by a left-nullspace projection of
its 6x3 feature Jacobian. PnP is association gating only, not a pose update.
Per-feature projected residuals are gated and then fused with a joint Joseph
covariance update. The clone is marginalized (retain current marginal).
Disjoint frame pairs avoid repeated raw pixel observations. This pilot is
not a full MSCKF, sliding-window optimizer, SLAM, or observability-constrained
VIO implementation. Rectified pixel noise independence and fixed calibration
are approximations; post-selection NIS is diagnostic, not chi-square evidence.
No known map or GT correction is used.

```bash
python scripts/run_euroc_stereo_inertial.py --sequence datasets/euroc/V1_02_medium --skip-pairs 100 --max-pairs 600 --include-structureless --output-dir results/euroc/pixel_pilot
```

Compare chained-position fixed/adaptive and pixel fixed/adaptive on the same
development frames. Pixel updates occur at at most half camera rate by design.
Report ATE, relative translation error, position NEES and NIS per residual DOF.
GT is only initialization and offline evaluation. No superiority or held-out
claim until verified. The Gaussian linearization can introduce spurious
orientation observability; further consistency analysis and long tracks are
future requirements before deployment.
