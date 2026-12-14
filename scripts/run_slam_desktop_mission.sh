#!/usr/bin/env bash
# Capture the same native mission that produces the MCAP. No manual motion.
set -eo pipefail
cd "$(dirname "$0")/.."
export AEGIS_NAV_GUI=true LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export AEGIS_NAV_DROPOUT_START_S=12.0 AEGIS_NAV_DROPOUT_DURATION_S=3.0
scenario="${1:-recovery}"
case "$scenario" in
  recovery) export AEGIS_NAV_DROPOUT=true
    runner=scripts/run_slam_navigation.sh
    out=results/slam/vio-vio-true-structureless-enriched-dropout-12.0-3.0 ;;
  dynamic) export AEGIS_NAV_DROPOUT=false
    runner=scripts/run_dynamic_navigation.sh
    out=results/dynamic/vio-vio-true-structureless-enriched ;;
  *) exit 2 ;;
esac
media="results/desktop-$scenario"
mkdir -p results
mkdir "$media"
wm= capture= mission=
cleanup() {
  if [ -n "$mission" ] && kill -0 "$mission" 2>/dev/null; then
    kill -TERM "$mission" 2>/dev/null || true
    wait "$mission" || true
  fi
  if [ -n "$capture" ] && kill -0 "$capture" 2>/dev/null; then
    kill -INT "$capture" 2>/dev/null || true
    wait "$capture" || true
  fi
  if [ -n "$wm" ]; then kill "$wm" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
openbox >"$media/openbox.log" 2>&1 & wm=$!
sleep 1
ffmpeg -nostdin -hide_banner -loglevel warning -y -f x11grab -framerate 10 \
  -video_size 1600x900 -i "$DISPLAY+0,0" -an -c:v libx264 -threads 2 \
  -preset ultrafast -crf 23 -pix_fmt yuv420p -movflags +faststart \
  "$media/mission.mp4" >"$media/ffmpeg.log" 2>&1 & capture=$!
capture_start=$SECONDS
bash "$runner" vio true structureless enriched >"$media/mission.log" 2>&1 & mission=$!
gui_status=1
while kill -0 "$mission" 2>/dev/null; do
  windows="$(wmctrl -l || true)"
  gz="$(printf '%s\n' "$windows" | awk 'tolower($0) ~ /gazebo/ {print $1; exit}')"
  rv="$(printf '%s\n' "$windows" | awk 'tolower($0) ~ /rviz/ {print $1; exit}')"
  if [ -n "$gz" ] && [ -n "$rv" ] && [ "$gz" != "$rv" ]; then
    if wmctrl -ir "$gz" -b remove,maximized_vert,maximized_horz && \
       wmctrl -ir "$rv" -b remove,maximized_vert,maximized_horz && \
       wmctrl -ir "$gz" -e 0,0,20,790,850 && \
       wmctrl -ir "$rv" -e 0,800,20,790,850; then
      wmctrl -lG >"$media/gui_windows.txt"
      echo "$((SECONDS-capture_start))" >"$media/windows_observed_offset_s.txt"
      gui_status=0
      break
    fi
  fi
  sleep 1
done
mission_status=0
wait "$mission" || mission_status=$?
mission=
capture_status=0
if kill -0 "$capture" 2>/dev/null; then
  kill -INT "$capture" || capture_status=1
  wait "$capture" || true
else
  wait "$capture" || capture_status=1
fi
capture=
if ! ffprobe -v error -show_format -show_streams -of json "$media/mission.mp4" >"$media/video_metadata.json"; then capture_status=1; fi
if [ "$gui_status" = 0 ] && [ "$capture_status" = 0 ]; then
  offset=$(cat "$media/windows_observed_offset_s.txt")
  ffmpeg -nostdin -hide_banner -loglevel error -y -ss "$((offset+2))" -i "$media/mission.mp4" \
    -frames:v 1 "$media/mission_poster.png" || capture_status=1
  test -s "$media/mission_poster.png" || capture_status=1
fi
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
trajectory_status=0
python3 scripts/evaluate_nav_trajectory.py "$out" || trajectory_status=$?
recovery_status=0
if [ "$scenario" = recovery ]; then
  python3 scripts/evaluate_nav_dropout.py "$out" || recovery_status=$?
fi
printf 'mission=%s\ntrajectory=%s\nrecovery=%s\ngui=%s\nvideo=%s\n' \
  "$mission_status" "$trajectory_status" "$recovery_status" "$gui_status" "$capture_status" | tee "$media/status.txt"
test "$mission_status" = 0 && test "$trajectory_status" = 0 && test "$recovery_status" = 0 && test "$gui_status" = 0 && test "$capture_status" = 0
