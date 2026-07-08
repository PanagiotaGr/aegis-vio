# Dataset Preparation

AEGIS-VIO can define loaders and experiment scaffolds for public robotics datasets, but it does **not** redistribute dataset files.

## EuRoC MAV

Status: **Prototype loader / Pending benchmark results**

Expected structure:

```text
datasets/euroc/MH_01_easy/mav0/
  imu0/data.csv
  cam0/data.csv
  cam0/data/
  state_groundtruth_estimate0/data.csv
```

Recommended experiment targets:

- `MH_01_easy`: nominal indoor flight baseline.
- `MH_04_difficult`: aggressive motion and degraded visual tracking.

## TUM-VI

Status: **Planned loader / Pending benchmark results**

TUM-VI should be used to evaluate visual-inertial robustness under motion, exposure variation, and camera/IMU synchronization assumptions. Benchmark claims remain Pending until a deterministic loader and metric script are committed.

## KITTI Odometry

Status: **Planned visual-odometry adapter / Pending benchmark results**

KITTI does not provide the same camera-IMU setup as EuRoC/TUM-VI in the basic odometry benchmark. Any KITTI result must clearly state whether it is visual-only, visual-inertial with external IMU, or a synthetic IMU experiment.

## ROS2 bags

Status: **Prototype**

A custom ROS2 bag loader should document:

- camera topic,
- IMU topic,
- camera intrinsics,
- IMU noise parameters,
- body-camera extrinsics,
- ground truth topic if available.

## Synthetic simulation

Status: **Implemented/Prototype depending on script coverage**

Synthetic experiments are useful for deterministic failure analysis but must not be presented as real-world benchmark performance. They should be used for ablation, calibration sanity checks, and visualization.
