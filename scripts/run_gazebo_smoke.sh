#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}"
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=offscreen
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export ROS_DOMAIN_ID=73
export GZ_PARTITION=aegis_ci
mkdir -p results/gazebo
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
ros2 bag record --storage mcap -o "$ROOT/results/gazebo/bag_$(date +%s)" /clock /camera/left/image_raw /camera/right/image_raw /imu/data /aegis/odom /aegis/risk /aegis/visual_updates /aegis/visual_dropout /aegis/requested_cmd_vel /cmd_vel /ground_truth/odom /wheel/odom >results/gazebo/bag.log 2>&1 &
bagger=$!
ros2 launch aegis_vio_ros gazebo.launch.py >results/gazebo/launch.log 2>&1 &
launcher=$!
cleanup() {
  kill -INT "$bagger" 2>/dev/null || true
  wait "$bagger" || true
  kill -INT "$launcher" 2>/dev/null || true
  wait "$launcher" || true
}
trap cleanup EXIT
ros2 run aegis_vio_ros smoke --output "$ROOT/results/gazebo" --ros-args -p use_sim_time:=true
