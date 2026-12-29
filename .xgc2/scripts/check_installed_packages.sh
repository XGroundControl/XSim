#!/usr/bin/env bash
set -euo pipefail
set +u
source /opt/ros/noetic/setup.bash
set -u
dpkg -s xgc-sim >/dev/null
depends="$(dpkg-query -W -f='${Depends}' xgc-sim)"
grep -Eq '(^|, )libxgc-xrpc3( |[(,]|$)' <<<"$depends"
grep -Eq '(^|, )libxgc-chassis-hold2( |[(,]|$)' <<<"$depends"
dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-noetic-xgc-geometry-msgs)" ge 2.0.0-4
dpkg --compare-versions "$(dpkg-query -W -f='${Version}' libxgc-chassis-hold2)" ge 0.2.0-6~focal
dpkg --compare-versions "$(dpkg-query -W -f='${Version}' libxgc-xrpc3)" ge 0.2.1-9~focal
test -s /usr/share/xgc2/process-definitions/xsim-world.json
dpkg-query -S /opt/xgc2/xsim/bin/xsim /opt/xgc2/xsim/share/xsim/fs150_native_flight_model.json /usr/share/xgc2/process-definitions/xsim-world.json
libraries="$(ldd /opt/xgc2/xsim/bin/xsim)"
if grep -E 'not found|libglfw|libEGL|libGL|libpcl|libopencv|libgomp|libxgc2-sensing' <<<"$libraries"; then
  echo "XSim's CPU entry requires an optional renderer" >&2
  exit 1
fi
copyright=/usr/share/doc/xgc-sim/copyright
for term in 'LicenseRef-XGC-NonCommercial-1.0' 'PX4 Development Team' 'PX4 Pro Drone Autopilot' 'Lorenz Meier' 'Niels Lohmann'; do
  grep -Fq "$term" "$copyright"
done
runtime=/opt/xgc2/xsim
share=$runtime/share/xsim
"$runtime/bin/xsim" --help
for doc in README.md docs/reference.md docs/native-sensing.md docs/contracts/simulation-v1.md; do
  test -s "$share/$doc"
done
python3 -B "$(dirname "$0")/../../tests/product_profile.py" "$runtime/bin/xsim" "$share/config/example.json"
files="$(dpkg -L xgc-sim)"
if grep -E 'liblightweight_vehicle|libros_io|xgc-rt-host|simulation_records_v1|/opt/ros/' <<<"$files"; then
  echo 'Unexpected files in the installed simulator' >&2
  exit 1
fi
