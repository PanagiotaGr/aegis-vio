#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}" LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=74 GZ_PARTITION=aegis_nav
mkdir -p results/nav2
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
launcher=""
cleanup() {
  local status=$?
  trap - EXIT
  if [ -n "$launcher" ]; then
    kill -INT -- "-$launcher" 2>/dev/null || true
    for _ in $(seq 1 10); do
      kill -0 -- "-$launcher" 2>/dev/null || break
      sleep 1
    done
    kill -TERM -- "-$launcher" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-$launcher" 2>/dev/null || true
    wait "$launcher" 2>/dev/null || true
  fi
  tail -n 150 results/nav2/launch.log || true
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
MODE="${1:-true}"
AMCL="${2:-true}"
GUI="${3:-false}"
BACKEND="${4:-chained}"
WORLD="${5:-}"
PILOT="${6:-nav_pilot}"
world_arg=()
if [ -n "$WORLD" ]; then world_arg=("world:=$WORLD"); fi
case "$AMCL:$GUI" in true:true|true:false|false:true|false:false) ;; *) exit 2 ;; esac
case "$MODE" in true|false) ;; *) exit 2 ;; esac
setsid ros2 launch aegis_vio_ros nav2_lab.launch.py require_vio:="$MODE" use_amcl:="$AMCL" gui:="$GUI" rviz:="$GUI" backend:="$BACKEND" "${world_arg[@]}" >results/nav2/launch.log 2>&1 &
launcher=$!
if [ "$GUI" = true ] && [ -n "${AEGIS_DESKTOP_READY:-}" ]; then
  timeout 65 bash -c 'until test -f "$AEGIS_DESKTOP_READY"; do sleep .2; done'
fi
timeout --signal=INT --kill-after=15s 340s ros2 run aegis_vio_ros "$PILOT" --output "$ROOT/results/nav2" --require-vio "$MODE" --use-amcl "$AMCL" --ros-args -p use_sim_time:=true
