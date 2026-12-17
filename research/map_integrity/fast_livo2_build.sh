#!/usr/bin/env bash
# Build the original ROS1 FAST-LIVO2 baseline and its pinned dependencies.
set -euo pipefail
out="$(realpath "$1")"
mkdir -p "$out" /tmp/livo_ws/src
# ROS1 catkin environment hooks may read unset shell variables.
# Retain strict error handling, but enable nounset only after initialization.
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
set +u
source /opt/ros/noetic/setup.bash
set -u
clone_pin() {
  local url="$1" rev="$2" dir="$3"
  git clone --no-checkout "$url" "$dir"
  git -C "$dir" checkout --detach "$rev"
  test "$(git -C "$dir" rev-parse HEAD)" = "$rev"
  printf '%s %s\n' "$url" "$rev" >> "$out/revisions.txt"
}
clone_pin https://github.com/strasdat/Sophus.git a621ff2e56c56c839a6c40418d42c3c254424b5c /tmp/livo_sophus
clone_pin https://github.com/Livox-SDK/Livox-SDK.git 9306596a2bf15c1343bc023b497465ed0a32909d /tmp/livo_sdk
clone_pin https://github.com/Livox-SDK/livox_ros_driver.git 3d240d5666129e1a3052e78ee8487a04b08fdda3 /tmp/livo_ws/src/livox_ros_driver
clone_pin https://github.com/xuankuzcr/rpg_vikit.git 6c886c8e5d83997806e00294826d528cea3581dd /tmp/livo_ws/src/rpg_vikit
clone_pin https://github.com/hku-mars/FAST-LIVO2.git 0d2c0346107b75b59934975adec9a6eeeb913c64 /tmp/livo_ws/src/FAST-LIVO2
# Modern std::complex setters, equivalent identity initialization.
python3 - <<'PY'
from pathlib import Path
p = Path('/tmp/livo_sophus/sophus/so2.cpp')
s = p.read_text()
old = 'unit_complex_.real() = 1.;\n  unit_complex_.imag() = 0.;'
assert s.count(old) == 1
p.write_text(s.replace(old, 'unit_complex_.real(1.);\n  unit_complex_.imag(0.);'))
p = Path('/tmp/livo_sophus/CMakeLists.txt')
s = p.read_text()
assert s.count('-Werror') == 1
p.write_text(s.replace('-Werror', ''))
PY
git -C /tmp/livo_sophus diff > "$out/sophus-compatibility.patch"
cmake -S /tmp/livo_sophus -B /tmp/livo_sophus/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-std=c++11
cmake --build /tmp/livo_sophus/build --target Sophus -j2
cmake --install /tmp/livo_sophus/build
cmake -S /tmp/livo_sdk -B /tmp/livo_sdk/build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/livo_sdk/build -j2
cmake --install /tmp/livo_sdk/build
test -f /usr/local/lib/liblivox_sdk_static.a
ldconfig
cd /tmp/livo_ws
# The upstream FAST-LIVO2 source includes Livox message headers even for Ouster.
# Generate those headers before building the full workspace.
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES=livox_ros_driver -DSophus_DIR=/tmp/livo_sophus/build
catkin_make -j1 -l1 -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES= -DSophus_DIR=/tmp/livo_sophus/build
test -x devel/lib/fast_livo/fastlivo_mapping
git -C src/FAST-LIVO2 diff --exit-code
git -C src/rpg_vikit diff --exit-code
dpkg-query -W > "$out/debian-packages.txt"
cmake --version > "$out/cmake-version.txt"
