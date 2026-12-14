#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
BACKEND="${1:-chained}"
case "$BACKEND" in chained|structureless|ground) ;; *) echo "Invalid backend"; exit 2 ;; esac
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}"
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=offscreen
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export ROS_DOMAIN_ID=73
export GZ_PARTITION=aegis_ci
export ROS_LOG_DIR="$ROOT/results/gazebo/ros_logs"
mkdir -p "$ROS_LOG_DIR"
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
python3 scripts/supervise_gazebo.py --output "$ROOT/results/gazebo" --backend "$BACKEND"
