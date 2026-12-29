#!/usr/bin/env bash
set -euo pipefail
[[ $# == 4 && "$1" == --install-root && "$3" == --output-dir ]] || { echo 'usage: package_debs.sh --install-root ROOT --output-dir DIR' >&2; exit 2; }
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
stage="$(realpath "$2")";out="$(realpath -m "$4")";mkdir -p "$out"
export LD_LIBRARY_PATH="/opt/ros/noetic/lib:${LD_LIBRARY_PATH:-}"
shlibs="$(mktemp -d "$out/shlibs.XXXXXX")"
trap 'rm -rf -- "$shlibs"' EXIT
mkdir -p "$shlibs/debian"
printf 'Source: xgc-sim\nSection: science\nPriority: optional\nMaintainer: XGroundControl Maintainers <apt@xgroundcontrol.com>\n\nPackage: xgc-sim\nArchitecture: any\n' > "$shlibs/debian/control"
deps="$(cd "$shlibs" && dpkg-shlibdeps -O -e"$stage/opt/xgc2/xsim/bin/xsim")";deps="${deps#shlibs:Depends=}"
for relation in 'libxgc-chassis-hold2 (>= 0.2.0-6~focal)' 'libxgc-xrpc3 (>= 0.2.1-9~focal)'; do
  if [[ ", $deps, " != *", $relation, "* ]]; then
    echo "Missing native dependency: $relation" >&2
    exit 1
  fi
done
meta="$root/.xgc2/product.yml"
if [[ -f "$root/.xgc2/release.yml" ]]; then meta="$root/.xgc2/release.yml"; fi
version="$(awk -F': *' '/^version:/ {print $2;exit}' "$meta")"
python3 "$root/.xgc2/scripts/package_debs.py" --version "$version" --stage "$stage" --output-dir "$out" \
 --depends "$deps, ros-noetic-roscpp, ros-noetic-mavros-msgs, ros-noetic-rosgraph-msgs, ros-noetic-xgc-geometry-msgs (>= 2.0.0-4)"
