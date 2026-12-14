# Known-map reprojection simulation

```bash
python scripts/run_known_map_sim.py --seeds 7 11 23 37 --output-dir results/known_map
```

A calibrated pinhole camera projects 3D landmarks using a known camera-to-body
extrinsic. A 15D ESKF fuses IMU measurements and a joint pixel residual. The
right-error Jacobian is tested against finite differences with nonidentity
extrinsics. Both methods receive the same pixels and IMU samples, including
an interval of high pixel noise, random feature removal and complete dropout.
The adaptive method uses visible feature count to inflate pixel covariance,
not the ground-truth position or actual pixel error. The inflation gain is a
design choice, not a calibrated parameter.

This is a geometric synthetic localization experiment, with known map and
perfect feature associations. It does NOT generate camera images, reconstruct
unknown landmarks, implement MSCKF, or demonstrate real-world VIO. Report the
unmodified results even if adaptation worsens a metric. The comparison is
an exploratory synthetic test, not a held-out evaluation of a trained model.
