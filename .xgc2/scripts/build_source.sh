#!/usr/bin/env bash
# Source build/install only. Caller supplies toolchain and dependency prefixes.
# No apt, Docker, publication or robot startup.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
work="${1:?usage: build_source.sh BUILD_DIR INSTALL_ROOT FS150_ASSET_SOURCE}"
stage="${2:?install root (DESTDIR)}"
assets="${3:?FS150 asset source}"
jobs="${BUILD_JOBS:-2}"
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || exit 2
math_include="${XGC_MATH_INCLUDE:-${XGC2_MATH_INCLUDE:-/usr/local/include}}"
if [[ -z "${XGC_MATH_INCLUDE:-}${XGC2_MATH_INCLUDE:-}" && ! -f "$math_include/xgc_math/scene.hpp" ]]; then
  math_include=/usr/include
fi
prefix_list="${CMAKE_PREFIX_PATH:-}"
prefix_list="${prefix_list//:/;}"
while [[ "$prefix_list" == *';;'* ]]; do prefix_list="${prefix_list//;;/;}"; done
prefix_list="${prefix_list#;}"
prefix_list="${prefix_list%;}"
cmake -S "$root/src/xsim" -B "$work/server" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/xgc2/xsim \
  -DCMAKE_PREFIX_PATH="$prefix_list" -DXSIM_ROS="${XSIM_ROS:-ON}" -DXSIM_LIDAR_COMPUTE=OFF -DXSIM_TESTS="${XGC2_SOURCE_TESTS:-OFF}" \
  -DXGC2_MATH_INCLUDE="$math_include" -DXSIM_WORLD_ONLY=OFF \
  -DFS150_ASSET_SOURCE_ROOT="$assets" \
  ${XGC2_XSIM_PYTHON:+-DPython3_EXECUTABLE="$XGC2_XSIM_PYTHON"}
cmake --build "$work/server" --parallel "$jobs"
DESTDIR="$stage" cmake --install "$work/server"
if [[ "${XGC2_SOURCE_TESTS:-OFF}" == ON ]]; then
  (cd "$work/server" && ctest --output-on-failure)
fi
