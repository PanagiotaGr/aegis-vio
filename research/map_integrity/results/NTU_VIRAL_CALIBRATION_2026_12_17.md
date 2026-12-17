# NTU VIRAL eee_03 original calibration verification — 2026-12-17

Original [calibration audit run 50026616261](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50026616261) succeeded; [artifact 17101737933](https://github.com/PanagiotaGr/aegis-vio/actions/runs/50026616261/artifacts/17101737933) contains all seven original YAML files and attribution. Original audit.json (calibration_audit.json) SHA256 59fac65f084f3a1de9cc728aec2fa244031bad9c588b37aa5f923dc3b569d092. The archived audit uses the original pinned eee_03 archive checksum. The following numerical checks were performed locally on those actual YAML files, not on simulated sensor data.

| Calibration | Measured translation norm m | det R | Orthogonality residual Frobenius |
|---|---:|---:|---:|
| Left camera | .125479 | .9999999947 | 1.25e-8 |
| Right camera | .135674 | .9999999959 | 1.37e-8 |
| Body IMU | 0 | 1 | 0 |
| Horizontal LiDAR | .074330 | 1 | 0 |
| Vertical LiDAR | .553082 | 1 | 0 |
| Leica prism | .401205 | 1 | 0 |

Original YAMLs state T_Body_Cam, T_Body_Lidar and T_Body_Prism, with parent Body in accompanying ROS transform comments. Interpret as sensor-to-body (p_B = R_BS p_S + t_BS). IMU transform is identity. Camera models pinhole/radial-tangential; resolution 752x480. Relative left-to-right transform inv(T_B_right) @ T_B_left has translation approximately [-.259051,-.001557,-.004654] m. Baseline .2590977566 m. OpenCV 4.13.0 stereoRectify, zero disparity, alpha=0 yields rectified focal length 400.22951 px, baseline .2590977557 m, full image ROIs. This is a geometric consistency check, not a feature-matching or estimator validation.

## Timing
The two YAML comments explicitly define t_imu = t_cam + t_shift. Left shift -0.0199575325817 s and right -0.0202463834234 s; difference 0.2888508417 ms. Preserve original timestamps and record any corrected estimator time separately. Apply correction at most once; check official baseline convention and whether the recording already has a correction before applying it. A common-time stereo observation remains an approximation. No timing correction has been applied to any recorded images in this audit.

## Blocking ambiguity in IMU noise
The original imu_v100.yaml contains duplicate top-level key gyro_std, with values 0.00367396706572 and 2.66e-05; the second is preceded by a comment referring to angular-velocity random walk. The default YAML loader silently retains the second value. Do not treat either value as verified gyro noise density or random walk, and do not silently relabel or overwrite the original. The updated audit exposes duplicates, retains raw YAML, and flags ambiguous inputs. Before VIO replay, verify noise definition and units against the official calibration procedure or pinned baseline configuration. This does not block a stereo-only or LiDAR-only pilot that does not consume ambiguous IMU noise. The first calibration run predates this duplicate detection. No actual pose estimate, deskew, fused estimator or safety validation yet.

Sources: official https://ntu-aris.github.io/ntu_viral_dataset/sensor_calibration.html and https://ntu-aris.github.io/ntu_viral_dataset/evaluation_tutorial.html ; original paper https://arxiv.org/abs/2202.00379. Evaluation must apply prism lever arm using estimated orientation, not unknown reference orientation. Research CI on the original PR failed I001 (extra blank line in test imports); this update fixes it and adds a duplicate-key regression test. Keep PR unmerged until updated checks pass.
