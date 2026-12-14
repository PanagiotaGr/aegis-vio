# Native guarded VIO navigation: controlled dropout

The original park/retreat trial tests physical occlusion, which may not occur in every run. This independent protocol explicitly suppresses actual incoming stereo updates at the estimator, leaving rendered camera frames, IMU, LiDAR, mapping and the existing guard live. This is a controlled software fault, not a physical optical occlusion. No synthetic measurements or replacement poses are supplied. Default behavior is unchanged outside this test.

The interruption begins 12 seconds after the first processed IMU, for two or three simulated seconds. The MCAP records the actual dropout flag, risk, accepted updates, applied commands, reference poses and raw sensors. A run must pass the existing navigation goal and clearance checks AND independently pass the dropout evidence check: prior nonzero motion, sustained high risk and zero commands after a 0.75 s grace interval, unchanged accepted update count during the interruption, new accepted update and recovered risk within five seconds, nonzero command and >=0.05 m sampled reference displacement within eight seconds after restoration. Receipt timestamps associated with /clock are approximate, and sampled checks are not continuous safety certification. A run in which the robot never moved before the interruption cannot be labeled recovered. No wheel/ground truth feedback is used.

```bash
AEGIS_NAV_DROPOUT=true AEGIS_NAV_DROPOUT_START_S=12.0 AEGIS_NAV_DROPOUT_DURATION_S=2.0 \
  bash scripts/run_slam_navigation.sh vio true structureless enriched
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD:${PYTHONPATH:-}" python3 scripts/evaluate_nav_dropout.py \
  results/slam/vio-vio-true-structureless-enriched-dropout-12.0-2.0
```

The original 3-second trial passed all eight recovery checks. The 2-second trial passed mission checks but failed the high-risk evidence check at a 2 ms cross-topic boundary. See [original results and MCAP analysis](evidence/NATIVE_RECOVERY_AND_TRAJECTORY_2026_12_14.md). The revised evaluator requires atomic visual health diagnostics; its native results are pending. The separate permanent occlusion comparison and prior failed trials remain retained. Do not equate transient interruption recovery with successful recovery under permanent occlusion or physical hardware.
