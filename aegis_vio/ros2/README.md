# ROS2 Prototype Interface

Status: **Prototype**

This directory documents the intended ROS2 interface for AEGIS-VIO. It is not a validated robot deployment package until tested inside a ROS2 workspace.

## Planned nodes

| Node | Status | Responsibility |
|---|---|---|
| `aegis_vio_node` | Prototype | Subscribe to camera/IMU streams, run the estimator, publish odometry and diagnostics. |
| `risk_monitor_node` | Prototype | Convert uncertainty and visual quality metrics into slow-down, halt, or relocalization requests. |
| `rviz_diagnostics_node` | Planned | Publish markers for covariance, trajectory, feature tracks, and risk state. |

## Topics

| Topic | Direction | Type | Status |
|---|---|---|---|
| `/camera/image_raw` | input | `sensor_msgs/msg/Image` | Planned |
| `/imu/data` | input | `sensor_msgs/msg/Imu` | Planned |
| `/aegis_vio/odometry` | output | `nav_msgs/msg/Odometry` | Prototype |
| `/aegis_vio/risk_score` | output | `std_msgs/msg/Float32` | Prototype |
| `/aegis_vio/safety_state` | output | `std_msgs/msg/String` | Prototype |
| `/aegis_vio/relocalization_request` | output | `std_msgs/msg/Bool` | Prototype |

## Parameters

```yaml
aegis_vio:
  imu_noise:
    gyro_sigma: 0.0015
    accel_sigma: 0.02
    gyro_bias_random_walk: 0.00001
    accel_bias_random_walk: 0.0001
  risk:
    threshold_caution: 0.45
    threshold_halt: 0.75
  vision:
    min_features: 40
    adaptive_measurement_noise: true
```

## Bag playback scaffold

```bash
ros2 bag play datasets/rosbags/example_bag
ros2 launch aegis_vio aegis_vio.launch.py params_file:=configs/ros2/aegis_vio.yaml
```

All ROS2 instructions are provisional until a CI or manually documented workspace validation is added.
