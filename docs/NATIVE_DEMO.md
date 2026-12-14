# Native Gazebo video protocol

The native demo uses the existing robot, physics, IMU, stereo sensor calibration,
estimator and health-conditioned guard. An additional static Gazebo camera
renders an external view of the robot. It does not provide any estimator
observations. The camera and telemetry are recorded from actual ROS 2 topics;
no prior recording or synthetic frame is substituted.

Run on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic:

```bash
bash scripts/run_native_demo.sh
```

The new output directory must not already exist. For another attempt use
`bash scripts/run_native_demo.sh results/native_demo_2`.

The experiment requires 13 s of simulated time after external camera startup,
camera and IMU observations, exact stereo pairs, independent GT samples,
visual updates, nonzero motion commands, measured displacement, and a zero
command during observed active dropout and high risk. The checks are
integration smoke checks, not an accuracy or collision safety certificate.
No video is publishable on a failed experiment. The video combines the
external camera and both onboard camera images with causally associated
telemetry; gaps are disclosed or fail rendering. The source revision and media
SHA-256 hashes are in report.json. The script exports CSV telemetry and logs,
not a new ROS bag; bag integration remains a separate experiment.

GitHub Actions `native-gazebo-demo.yml` runs this native experiment.
A separate publish job on main checks successful execution, the exact source
revision and each media hash. It commits the MP4, 800-pixel GIF, poster and
report to assets/readme and updates only the marked README section. It
does not publish an old video if the simulator fails or a newer main revision
appears. If repository settings prohibit Actions from writing to main, the
successful recording remains downloadable as an artifact.

The previous native simulator smoke report is available at
[GAZEBO_DEMO.md](evidence/GAZEBO_DEMO.md). It is historical evidence, not this run.
