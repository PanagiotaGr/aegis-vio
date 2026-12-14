#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
BACKEND="${1:-chained}"
case "$BACKEND" in chained|structureless) ;; *) echo "Invalid backend"; exit 2 ;; esac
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
bagger=""
launcher=""
# Each process gets its own group, including child Gazebo server and ROS nodes.
# Bound shutdown even if an external plugin or rosbag refuses to exit.
stop_group() {
  local pid="$1"
  [ -n "$pid" ] || return 0
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in $(seq 1 10); do
    kill -0 -- "-$pid" 2>/dev/null || break
    sleep 1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  sleep 2
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
cleanup() {
  local status=$?
  trap - EXIT
  stop_group "$bagger"
  stop_group "$launcher"
  echo "=== ROS bag integrity ==="
  local bag_found=0
  for bag in results/gazebo/bag_*/; do
    if [ -f "$bag/metadata.yaml" ] && timeout 15s ros2 bag info "$bag"; then
      bag_found=1
    fi
  done
  if [ "$bag_found" -ne 1 ]; then
    echo "Missing or unreadable finalized ROS bag"
    if [ "$status" -eq 0 ]; then status=1; fi
  fi
  echo "=== Gazebo launch log tail ==="
  tail -n 120 results/gazebo/launch.log || true
  echo "=== ROS bag log tail ==="
  tail -n 60 results/gazebo/bag.log || true
  if [ -f results/gazebo/report.json ]; then
    cat results/gazebo/report.json
  fi
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid ros2 bag record --storage mcap -o "$ROOT/results/gazebo/bag_$(date +%s)" /clock /camera/left/image_raw /camera/right/image_raw /imu/data /aegis/odom /aegis/risk /aegis/visual_updates /aegis/visual_dropout /aegis/requested_cmd_vel /cmd_vel /ground_truth/odom /wheel/odom >results/gazebo/bag.log 2>&1 &
bagger=$!
setsid ros2 launch aegis_vio_ros gazebo.launch.py backend:="$BACKEND" >results/gazebo/launch.log 2>&1 &
launcher=$!
timeout --signal=INT --kill-after=15s 210s ros2 run aegis_vio_ros smoke --output "$ROOT/results/gazebo" --backend "$BACKEND" --ros-args -p use_sim_time:=true
