#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${DOCKER_IMAGE:-ghcr.io/xgc-team/xgc2-images/xgc2-build-focal-full-noetic:1.0.11@sha256:6b1d4d63de788034a79c7e5531f93a48e25aaf0e62a8f839d7adcc37d438c99c}"
work="${WORK_DIR:-$root/.work/docker}";out="${OUTPUT_DIR:-$root/debs}"
native_contracts=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --work-dir) work="$2"; shift 2 ;;
    --output-dir) out="$2"; shift 2 ;;
    --native-contracts) native_contracts=true; shift ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
if [[ -n "${XGC2_DEPENDENCY_SET_DIGEST:-}" && ! "${XGC2_DEPENDENCY_SET_DIGEST}" =~ ^[0-9a-f]{64}$ ]]; then
  echo 'XGC2_DEPENDENCY_SET_DIGEST must be empty or 64 lowercase hex characters' >&2; exit 2
fi
if [[ -n "${XGC2_APT_OVERLAY_URL:-}" && -z "${XGC2_DEPENDENCY_SET_DIGEST:-}" ]]; then
  echo 'XGC2_APT_OVERLAY_URL requires XGC2_DEPENDENCY_SET_DIGEST' >&2; exit 2
fi
mkdir -p "$work" "$out"
container_name="xgc2-xsim-build-$(date +%s)-$$"
container_created=false
cleanup() {
  if [[ "$container_created" == true ]]; then
    docker rm -f "$container_name" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# The container installs the declared XGC dependencies internally.
# Only source inputs are mounted; docker cp leaves host output owned by the caller.
docker create --name "$container_name" -i --cpus 2 --pids-limit 256 \
  -e DEBIAN_FRONTEND=noninteractive -v "$root:/source:ro" \
  -e SOURCE_DATE_EPOCH -e XGC2_APT_SOURCE_URL \
  -e "XGC2_APT_OVERLAY_URL=${XGC2_APT_OVERLAY_URL:-}" \
  -e "XGC2_DEPENDENCY_SET_DIGEST=${XGC2_DEPENDENCY_SET_DIGEST:-}" \
  -e "XSIM_NATIVE_CONTRACTS=$native_contracts" \
  "$image" bash -s >/dev/null
container_created=true
docker start -ai "$container_name" <<'XSIM_BUILD'
set -euo pipefail
# System development packages belong to the selected XGC2 build image.
# Fail closed if the image lacks them; product CI does not bootstrap toolchains.
dpkg-query -W libeigen3-dev nlohmann-json3-dev >/dev/null
bash /source/.xgc2/scripts/product-apt.sh focal
apt-get update -o Dir::Etc::sourcelist=/etc/apt/sources.list.d/xgc2.list -o Dir::Etc::sourceparts=-
math_version="$(bash /source/.xgc2/scripts/sdk-version.sh libxgc-math-scene-dev focal)"
control_version="$(bash /source/.xgc2/scripts/sdk-version.sh libxgc-math-control-dev focal)"
hold_version="$(bash /source/.xgc2/scripts/sdk-version.sh libxgc-chassis-hold-dev focal)"
xrpc_version="$(bash /source/.xgc2/scripts/sdk-version.sh libxgc-xrpc-dev focal)"
apt-get install -y --no-install-recommends "libxgc-math-scene-dev=$math_version" "libxgc-math-control-dev=$control_version" \
  "libxgc-chassis-hold-dev=$hold_version" "libxgc-xrpc-dev=$xrpc_version" ros-noetic-xgc-geometry-msgs=2.0.0-4
test "$(dpkg-query -W -f='${Version}' libxgc-chassis-hold-dev)" = "$hold_version"
test "$(dpkg-query -W -f='${Version}' libxgc-chassis-hold2)" = "$hold_version"
test "$(dpkg-query -W -f='${Version}' libxgc-xrpc-dev)" = "$xrpc_version"
test "$(dpkg-query -W -f='${Version}' libxgc-xrpc3)" = "$xrpc_version"
python3 /source/.xgc2/scripts/check_build_inputs.py
python3 /source/src/xsim/models/px4_v1_12_3/verify_sources.py
test "$(dpkg-query -W -f='${Version}' libxgc-math-scene-dev)" = "$math_version"
test "$(dpkg-query -W -f='${Version}' libxgc-math-control-dev)" = "$control_version"
geometry_version="$(dpkg-query -W -f='${Version}' ros-noetic-xgc-geometry-msgs)"
dpkg --compare-versions "$geometry_version" eq '2.0.0-4'
test -f /usr/include/xgc_math/scene.hpp
test -f /usr/include/xgc_math/scene/ellipse_ring.hpp
if [[ "$XSIM_NATIVE_CONTRACTS" == true ]]; then
  bash /source/.xgc2/scripts/check_native_contracts.sh /source/.xgc2/build-inputs/fs150
fi
bash /source/.xgc2/scripts/build_package.sh /source/.xgc2/build-inputs/fs150 /output
apt-get install -y /output/xgc-sim_*.deb
bash /source/.xgc2/scripts/check_installed_packages.sh
bash /source/.xgc2/scripts/check_native_package_payload.sh /output /output
XSIM_BUILD
docker cp "$container_name:/output/." "$(realpath "$out")/"
