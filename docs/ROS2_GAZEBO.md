# ROS 2 Jazzy / Gazebo Harmonic

This experiment uses Gazebo physics, two rendered pinhole cameras, the IMU
system, differential-drive actuation, independent simulator odometry and the
official ros_gz bridge. Stereo VO triangulates landmarks from images; the
IMU ESKF fuses chained VO position estimates with heuristic measurement noise.
It is loosely coupled and ignores correlation in chained VO, not a fully
calibrated or tightly coupled VIO system. The known spawn pose is initialization
only; ground truth and wheel odometry are not estimator inputs.

## Ubuntu 24.04, ROS Jazzy

Install ROS Jazzy using https://docs.ros.org/en/jazzy/Installation.html
and run:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-cv-bridge python3-opencv python3-numpy python3-colcon-common-extensions ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap
bash scripts/run_gazebo_smoke.sh
```

For manual operation, source /opt/ros/jazzy/setup.bash, set PYTHONPATH to the
repository root, build only aegis_vio_ros with colcon, source install/setup.bash,
and launch `ros2 launch aegis_vio_ros gazebo.launch.py`. The old aegis_vio ROS
package remains a scaffold; the new package deliberately uses a distinct name.
The simulation starts headless. To view, run `gz sim -g` with the same GZ_PARTITION.

## Topics

- /camera/left/image_raw and /camera/right/image_raw: real Gazebo-rendered frames
- /imu/data: simulated IMU
- /aegis/odom: estimator pose and marginal pose covariance
- /aegis/risk: uncalibrated diagnostic score (not probability)
- /aegis/visual_updates: successful visual position corrections
- /aegis/visual_dropout: injected stereo blackout interval
- /aegis/requested_cmd_vel: requested motion
- /cmd_vel: health-gated motion command
- /ground_truth/odom: independent simulator evaluation reference
- /wheel/odom: wheel odometry, not used by the estimator

The experiment drops stereo measurements during simulation seconds 5–7
while still receiving rendered images. The command guard stops on stale
estimator data, stale requests or high risk. The smoke recorder publishes a
bounded forward request and records actual command and ground-truth streams.
A successful smoke test requires actual visual updates, sensor traffic,
motion and a zero command during the injected dropout after motion; it is not evidence of obstacle
avoidance, stopping-distance guarantees, recovery, or physical robot safety.
No fake ground-truth observations are fed to the filter.
The world uses visual-only decorations, not an obstacle-avoidance benchmark.

The smoke runner records actual ROS topics to an MCAP rosbag, plus CSV and a JSON report. The report includes unaligned position ATE against timestamp-bracketed simulator ground truth, the association count, and whether a high-risk dropout caused the guard to publish zero after movement. Replay with `ros2 bag play <bag_directory> --clock`. This is simulator evidence only.

## Runtime troubleshooting

The smoke script prints a wall-clock heartbeat every ten seconds with simulated time, sensor counts, estimator updates and risk. The outer process is bounded to 210 seconds with a 15-second kill grace; simulator and rosbag process-group cleanup is bounded as well. Launch and bag log tails are printed even on failure. A timeout or missing sensor is a failed experiment, not evidence of success. These diagnostics do not relax any smoke-test acceptance criteria.

## Comparative simulator validation

Select `bash scripts/run_gazebo_smoke.sh chained` or `bash scripts/run_gazebo_smoke.sh structureless` to exercise the two real ROS backends. Both keep the same guard, world and failure injection. Runs are separate closed-loop experiments, not identical sensor streams. The recorder also exports wheel odometry and reports matched displacement-only RMSE for VIO, wheel odometry and a stationary baseline, with initial translation removed and no fitted rotation or scale. Wheel odometry is never fed into VIO. Absolute unaligned VIO metrics remain separate. The shell checks that the MCAP bag is finalized and readable; a failed bag cannot be reported as a successful integration job. This does not imply reliable localization or safety.

## Experimental ground-constrained VIO

Run `bash scripts/run_gazebo_smoke.sh ground` for the additional chained stereo/IMU backend. It assumes the robot is stationary for the first 0.75 simulated seconds, checks sample statistics, estimates initial IMU biases and then applies soft body-frame lateral/vertical velocity constraints at up to 10 Hz. A NIS gate rejects strongly inconsistent constraints. No wheel odometry or ground truth enters this estimator. This is valid only for the level-ground low-slip differential-drive experiment, not EuRoC MAV or general 3D motion. Compare actual held-out simulation runs; no guaranteed error improvement. Noise and startup thresholds are uncalibrated engineering choices.
