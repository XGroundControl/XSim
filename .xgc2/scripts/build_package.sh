#!/usr/bin/env bash
set -euo pipefail
[[ $# == 2 ]] || { echo 'usage: build_package.sh FS150_ASSET_SOURCE OUTPUT' >&2; exit 2; }
sim_source="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
fs150_source="$(realpath "$1")"
package_output="$(realpath -m "$2")"
[[ -f "$sim_source/src/xsim/main.cpp" && -f "$fs150_source/scripts/generate_native_flight_model.py" && -f "${XGC_MATH_INCLUDE:-${XGC2_MATH_INCLUDE:-/usr/include}}/xgc_math/scene.hpp" ]] || { echo 'FS150 assets and installed Math 0.6.0 scene headers are required' >&2; exit 2; }
build_cmake_prefix="${CMAKE_PREFIX_PATH:-}"
set +u
source /opt/ros/noetic/setup.bash
set -u
# An empty prefix can resolve a merged /usr package via /lib and yield /include.
export CMAKE_PREFIX_PATH="${build_cmake_prefix:+$build_cmake_prefix:}${CMAKE_PREFIX_PATH:-/opt/ros/noetic}"
mkdir -p "$package_output"
build_output="$(mktemp -d "$package_output/build.XXXXXX")"
trap 'rm -rf -- "$build_output"' EXIT
XSIM_ROS=ON XGC2_SOURCE_TESTS=ON XGC2_MATH_INCLUDE="${XGC_MATH_INCLUDE:-${XGC2_MATH_INCLUDE:-/usr/include}}" \
  "$sim_source/.xgc2/scripts/build_source.sh" "$build_output" "$build_output/stage" "$fs150_source"
"$sim_source/.xgc2/scripts/package_debs.sh" --install-root "$build_output/stage" --output-dir "$package_output"
cp -a "$build_output/stage/opt" "$build_output/stage/usr" "$package_output/"
sha256sum "$package_output"/*.deb > "$package_output/SHA256SUMS"
