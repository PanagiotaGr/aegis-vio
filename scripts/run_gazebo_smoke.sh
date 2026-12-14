#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}"
export LIBGL_ALWAYS_SOFTWARE=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export ROS_DOMAIN_ID=73
export GZ_PARTITION=aegis_ci
mkdir -p results/gazebo
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
ros2 launch aegis_vio_ros gazebo.launch.py >results/gazebo/launch.log 2>&1 &
launcher=$!
cleanup() {
  kill -INT "$launcher" 2>/dev/null || true
  wait "$launcher" || true
}
trap cleanup EXIT
ros2 run aegis_vio_ros smoke --output "$ROOT/results/gazebo" --ros-args -p use_sim_time:=true
