# Real EuRoC data in ROS 2

The converter writes native ROS 2 Jazzy MCAP directly from recorded EuRoC ASL grayscale images and IMU CSV measurements. It preserves nanosecond stamps, native pixels and units. No simulator, synthetic sensor stream, ground-truth topic, resampling or pose correction is used.

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/euroc_to_rosbag.py --sequence datasets/euroc/V1_02_medium --output results/euroc_rosbag/run1
ros2 bag info results/euroc_rosbag/run1/bag
ros2 bag play results/euroc_rosbag/run1/bag --clock
```

The converter retains all raw camera and IMU measurements within the first-to-last synchronized stereo timestamps in the common reference overlap. Each camera also carries raw intrinsics and distortion via CameraInfo; its projection matrix describes the unrectified monocular image, not a stereo rectification. Exact stereo extrinsics and IMU noise parameters are supplied as the original sensor YAML files beside the bag. No TF or reference poses are published by this converter. The existing live Gazebo estimator has Gazebo-specific calibration and must not be used unchanged for EuRoC playback.

The report requires exact source topic counts, chronological storage, matching header timestamps, and per-topic SHA-256 equality of serialized messages before/after reading the MCAP. The workflow retains reports and calibration only, not the large raw-derived bag. Local conversion creates the bag. This proves data conversion integrity if the native test passes, not VIO accuracy or live playback performance. Native replay into a dataset-calibrated VIO node remains a separate experiment.
