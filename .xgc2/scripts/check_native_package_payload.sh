#!/usr/bin/env bash
set -euo pipefail
[[ $# == 2 ]] || exit 2
install_root="$1";deb_dir="$2";work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
shopt -s nullglob
debs=("$deb_dir"/xgc-sim_*.deb);[[ ${#debs[@]} == 1 ]]
all=("$deb_dir"/*.deb)
[[ "${#all[@]}" == 1 ]]
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
meta="$root/.xgc2/product.yml"
if [[ -f "$root/.xgc2/release.yml" ]]; then meta="$root/.xgc2/release.yml"; fi
version="$(awk -F': *' '/^version:/ {print $2;exit}' "$meta")"
[[ "$(dpkg-deb -f "${debs[0]}" Version)" == "$version" ]]
[[ "$(dpkg-deb -f "${debs[0]}" Package)" == xgc-sim ]]
dpkg-deb --extract "${debs[0]}" "$work/payload"
test -s "$work/payload/usr/share/doc/xgc-sim/copyright"
for path in /opt/xgc2/xsim/bin/xsim /opt/xgc2/xsim/share/xsim/fs150_native_flight_model.json /usr/share/xgc2/process-definitions/xsim-world.json;do cmp "$install_root$path" "$work/payload$path";done
listing="$(dpkg-deb -c "${debs[0]}")"
if grep -E 'liblightweight_vehicle|libros_io|xgc-rt-host|simulation_records_v1|/opt/ros/|libxgc2-sensing-gpu|share/xgc2-sensing' <<<"$listing"; then
  echo 'Simulator payload contains a retired component or an optional renderer' >&2
  exit 1
fi
server="$work/payload/opt/xgc2/xsim/bin/xsim"
if readelf -d "$server" | grep -E 'NEEDED.+(libGL|libEGL|libglfw|libpcl|libopencv|libxgc2-sensing)'; then
  echo 'Unexpected rendering dependency in CPU runtime' >&2
  exit 1
fi
if LC_ALL=C grep -aEq 'XGC2_SENSING_GPU_LIBRARY|xgc2_sensing_gpu_entry|opengl_pointcloud_render|libxgc2-sensing-gpu' "$server"; then
  echo 'Unexpected renderer loader in CPU runtime' >&2
  exit 1
fi
echo 'PASS standalone XSim payload and native management interface'
