#!/usr/bin/env bash
# Native Jazzy/Gazebo/SLAM benchmark. Never overwrites an earlier run.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}" LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=76 GZ_PARTITION=aegis_slam
SOURCE="${1:-wheel}"
MODE="${2:-false}"
BACKEND="${3:-ground}"
SCENE="${4:-baseline}"
HEALTH_GATE="${AEGIS_SLAM_HEALTH_GATE:-false}"
case "$HEALTH_GATE" in true|false) ;; *) exit 2 ;; esac
DROPOUT="${AEGIS_NAV_DROPOUT:-false}"
START="${AEGIS_NAV_DROPOUT_START_S:-12.0}"
DURATION="${AEGIS_NAV_DROPOUT_DURATION_S:-2.0}"
case "$DROPOUT" in true|false) ;; *) exit 2 ;; esac
if [ "$DROPOUT" = true ] && [ "$SOURCE:$MODE" != vio:true ]; then echo "Dropout experiment requires guarded VIO localization" >&2; exit 2; fi
case "$BACKEND" in chained|structureless|ground) ;; *) exit 2 ;; esac
case "$SCENE" in baseline|enriched) ;; *) exit 2 ;; esac
case "$SOURCE:$MODE" in wheel:false|wheel:true|vio:true) ;; *) echo "Invalid experiment mode" >&2; exit 2 ;; esac
OUT="$ROOT/results/slam/${SOURCE}-vio-${MODE}"
if [ "$SCENE" != baseline ] || [ "$BACKEND" != ground ]; then OUT="$OUT-$BACKEND-$SCENE"; fi
if [ "$DROPOUT" = true ]; then OUT="$OUT-dropout-$START-$DURATION"; fi
if [ "$HEALTH_GATE" = true ]; then
  [ "$SOURCE:$MODE" = vio:true ] || exit 2
  OUT="$OUT-health-gate"
fi
mkdir -p "$(dirname "$OUT")"
mkdir "$OUT"
world_arg=()
if [ "$SCENE" = enriched ]; then
  python3 scripts/enrich_nav_world.py "$ROOT/ros2_ws/src/aegis_vio_ros/worlds/aegis_nav_lab.sdf" "$OUT/world.sdf"
  sha256sum "$OUT/world.sdf" > "$OUT/world.sha256"
  world_arg=("world:=$OUT/world.sdf")
fi
printf "backend=%s\nscene=%s\ndropout=%s\ndropout_start_s=%s\ndropout_duration_s=%s\n" "$BACKEND" "$SCENE" "$DROPOUT" "$START" "$DURATION" > "$OUT/configuration.txt"
printf "slam_health_gate=%s\n" "$HEALTH_GATE" >> "$OUT/configuration.txt"
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
launcher=""
recorder=""
stop_group() {
  local pid="$1"
  [ -n "$pid" ] || return 0
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in $(seq 1 15); do
    kill -0 -- "-$pid" 2>/dev/null || break
    sleep 1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
cleanup() {
  local status=$?
  trap - EXIT
  stop_group "$recorder"
  stop_group "$launcher"
  echo "=== Estimator and scan synchronization diagnostics ==="
  grep -E "Estimator failed|IMU continuity failure|sensor_health|scan_sync|event queue exceeded" "$OUT/launch.log" | tail -n 80 || true
  tail -n 100 "$OUT/launch.log" || true
  # Preserve finalized bag metadata even when the mission itself fails.
  if [ ! -s "$OUT/bag/metadata.yaml" ]; then
    echo "Missing finalized ROS bag metadata" >&2
    if [ "$status" = 0 ]; then status=1; fi
  elif ! ros2 bag info "$OUT/bag" >"$OUT/bag_info.txt"; then
    if [ "$status" = 0 ]; then status=1; fi
  fi
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
git -c safe.directory="$ROOT" rev-parse HEAD >"$OUT/revision.txt"
setsid ros2 launch aegis_vio_ros slam_nav_lab.launch.py odom_source:="$SOURCE" require_vio:="$MODE" backend:="$BACKEND" dropout:="$DROPOUT" dropout_start_s:="$START" dropout_duration_s:="$DURATION" slam_health_gate:="$HEALTH_GATE" gui:="${AEGIS_NAV_GUI:-false}" rviz:="${AEGIS_NAV_GUI:-false}" "${world_arg[@]}" >"$OUT/launch.log" 2>&1 &
launcher=$!
setsid ros2 bag record -s mcap -o "$OUT/bag" /clock /scan /scan_slam /imu/data /camera/left/image_raw /camera/right/image_raw /wheel/odom /aegis/odom /nav/odom /tf /tf_static /map /global_costmap/costmap /local_costmap/costmap /plan /cmd_vel /aegis/requested_cmd_vel /aegis/risk /aegis/visual_dropout /aegis/visual_health /aegis/visual_updates /aegis/frontend_diagnostics /aegis/nav_guard_diagnostics /ground_truth/odom >"$OUT/record.log" 2>&1 &
recorder=$!
timeout --signal=INT --kill-after=15s 340s ros2 run aegis_vio_ros slam_pilot --output "$OUT" --slam --odom-source "$SOURCE" --use-amcl false --require-vio "$MODE" --ros-args -p use_sim_time:=true
