# Native simulation stress suite

This is the primary successor to the historical numerical synthetic suite. Each run starts actual Gazebo Harmonic physics, native ROS 2 Jazzy, sensor bridge, AEGIS estimator, watchdog and a bounded recorder. No generated pose/error/risk curves are accepted as experimental results.

| Scenario | Intervention |
|---|---|
| nominal | Original textured Gazebo world, no deliberate dropout |
| blur | Horizontal nine-pixel box filter on the actual live rendered stereo frames; not exposure-integrated optical motion blur |
| low_light | Reduced native scene ambient and directional lighting plus material ambient |
| feature_poor | Remove only visual-only landmarks; collision geometry unchanged |
| feature_dropout | Existing estimator stereo suppression between elapsed 5 and 7 s |
| imu_noise | Native SDF per-axis Gaussian IMU noise, gyro 0.02 rad/s and accel 0.15 m/s² standard deviation |
| mixed | Combined low light, feature-poor, IMU noise, blur and dropout |

The unchanged guard receives actual risk estimates, and only its commands drive the physical simulation. The harness requests a fixed slow forward/turn command. It does not use ground truth to control the robot. Raw images, IMU, odometry, commands, risk, visual updates and, for blur, the actual filtered images are retained in native MCAP. The image metrics are computed from the actual received frames. The original smoke experiment stays available for backwards-compatible regression testing.

A successful capture is **not** a successful estimator or navigation mission. The report separately records actual visual corrections, nonzero commands, high-risk fraction, guard observation, and independent simulated reference error. No movements are invented if the robot halts. A trial fails capture if data are missing, the recording is incomplete or the guard applies a nonzero command during a sustained high-risk observation (after a 0.3 s observer grace interval). This sampled check does not certify safety. Native runs are single realizations, not statistically independent repetitions. Gazebo data are simulated; EuRoC remains the separately verified real-world dataset.

## Reproduce

On Ubuntu 24.04 with ROS 2 Jazzy and the dependencies in the workflow:

```bash
bash scripts/run_native_stress.sh nominal structureless
bash scripts/run_native_stress.sh blur structureless
bash scripts/run_native_stress.sh low_light structureless
bash scripts/run_native_stress.sh feature_poor structureless
bash scripts/run_native_stress.sh feature_dropout structureless
bash scripts/run_native_stress.sh imu_noise structureless
bash scripts/run_native_stress.sh mixed structureless
```

The CI matrix also includes chained nominal and mixed controls. Each trial retains the generated SDF, revision, world hash, CSVs, logs, report and MCAP. The output must be a new directory. No benchmark accuracy is asserted before native logs are available. The old Python synthetic experiments are retained only for historical comparison/unit testing; they are not Gazebo evidence.
