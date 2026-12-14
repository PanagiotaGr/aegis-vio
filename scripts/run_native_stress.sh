#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}" LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_DOMAIN_ID=83 GZ_PARTITION="aegis_stress_$$"
SCENARIO="${1:-nominal}"
BACKEND="${2:-structureless}"
OUTPUT="${3:-results/native_stress/$SCENARIO-$BACKEND}"
cd ros2_ws
colcon build --packages-select aegis_vio_ros
source install/setup.bash
cd "$ROOT"
python3 scripts/run_native_stress.py --scenario "$SCENARIO" --backend "$BACKEND" --output "$OUTPUT"
