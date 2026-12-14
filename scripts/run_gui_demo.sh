#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}" LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=76 GZ_PARTITION="aegis_gui_$$"
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
export ROOT
export DEMO_OUTPUT="$ROOT/${1:-results/gui_demo}"
xvfb-run -a -s '-screen 0 1600x900x24 +extension GLX +render -noreset' bash -c '
  openbox >/tmp/aegis-openbox.log 2>&1 &
  wm=$!
  trap "kill $wm 2>/dev/null || true" EXIT
  sleep 1
  python3 "$ROOT/scripts/run_gui_demo.py" --output "$DEMO_OUTPUT"
'
