# XSim

Run FS150, Scout Mini and Mecanum plants together, start one process per
slot, or link the C++ dynamics library. The `xgc-sim` package provides the
CPU service, ROS 1 and shared memory on Ubuntu Focal. It needs no display.

## First run

After installing `xgc-sim`, run these commands in Bash. The example has
three simulated plants, one scanner and a wall. It uses no ROS master.

```bash
source /opt/ros/noetic/setup.bash
sim=/opt/xgc2/xsim/bin/xsim
cfg=/opt/xgc2/xsim/share/xsim/config
"$sim" --describe
"$sim" --validate --io-mode none --experiment-stdin \
  --scene-file "$cfg/scene.json" < "$cfg/example.json"
(
set -e
runtime=$(mktemp -d)
"$sim" --experiment-stdin --run-id demo --target-id local \
  --socket "$runtime/world.sock" --io-mode none --measure-ms 3000 \
  --scene-file "$cfg/scene.json" < "$cfg/example.json"
test ! -e "$runtime/world.sock"
rm -f -- "$runtime/world.sock.xrpc.lock"
rmdir "$runtime"
)
```

`--describe` reports compiled features. `--validate` checks the selected
plants, timing, scene and transport offline. It does not probe devices.
`--measure-ms` runs the service for a bounded interval, prints JSON and
stops. Compare `steps_wall_hz` and `output_frames_wall_hz` with each sensor's
`scans_wall_hz`. These measure server activity. To measure reception, use
the [consumer checks](docs/reference.md#measure-delivery).

Omit `--measure-ms` to keep the service running until SIGINT or SIGTERM.
XRPC leaves a lock file after closing the socket. The example cleans it
up only after the sole process using this temporary directory exits.
Keep lock files in shared or supervisor-managed directories. The
[mode and timing guide](docs/reference.md) covers station, XRoboPod,
onboard Agent, HIL and mixed sessions, including how to isolate clocks.
See [native sensing](docs/native-sensing.md) for scanner settings and the
optional source-only compute path. Both `auto` and `cpu` select CPU.
The package rejects `gpu` for a native scanner.

## Build from source

For caller-paced dynamics, build `examples/embedded` from the source
repository. Its CMake project links `XSim::World` and uses `embedded.hpp`.
Only the application calls `step()`. The Debian package supplies no headers.

```bash
assets="$PWD/.xgc2/build-inputs/fs150"
cmake -S examples/embedded -B build/embed -DCMAKE_BUILD_TYPE=Release \
  -DFS150_ASSET_SOURCE_ROOT="$assets"
cmake --build build/embed --parallel 2
(cd build/embed && ctest -V)
```

The service needs CMake 3.16+, C++17, Python 3, Eigen, nlohmann JSON, XGC
Math scene and control, Chassis Hold and XRPC development packages. ROS
builds also need Noetic with MAVROS messages and XGC geometry messages.
Set the dependency prefixes before building. For a native service without
ROS, use

```bash
XSIM_ROS=OFF XGC2_SOURCE_TESTS=ON .xgc2/scripts/build_source.sh \
  "$PWD/build/native" "$PWD/build/stage" "$assets"
```

The script stages a CPU install. ROS defaults to ON. Set `BUILD_JOBS`,
`CMAKE_PREFIX_PATH`, `XGC2_MATH_INCLUDE` or `XGC2_XSIM_PYTHON` to select
the prepared toolchain. The service API is documented in
[Simulation v1](docs/contracts/simulation-v1.md).

## Optional ROS measurement model

For a simulation-only XSim Session, merge
[`config/sensor-model.parameters.json`](config/sensor-model.parameters.json)
into `scene.parameters` before freezing the Session. Choose `ros` or `hybrid`
I/O. SHM continues to contain plant state. The measurement model is rejected
for physical/HIL and mixed real/simulated Sessions. Omit `sensorModel` to
retain legacy measurements, including the existing 1e-7 m localization jitter,
paired `map/map` feedback, and the original rate defaults.

The example requests 200 Hz raw IMU through the existing
`telemetryRatesHz.imu_raw` setting. The output snapshot rate caps delivery.
FS150 emits both IMU topics, Scout emits raw IMU, and Mecanum emits IMU.
For Mecanum, use `telemetryRatesHz.imu`. The example sets synthetic test inputs.

| Optional `sensorModel` key | Meaning |
| --- | --- |
| `accelBias`, `gyroBias` | Constant body FLU offsets as three signed numbers in m/s² and rad/s. |
| `accelStd`, `gyroStd` | Three independent per-sample Gaussian standard deviations in m/s² and rad/s. The covariance diagonals contain their squares. Simultaneous IMU and raw samples share the draw. Raw attitude stays unavailable. |
| `mocapPositionStd`, `mocapRotationStd` | Three Gaussian standard deviations in world XYZ meters and local roll, pitch, yaw radians. Rotation is right-multiplied as Rz Ry Rx. Velocity stays in world coordinates. |
| `mocapDelayMs` | Fixed simulated delay in [0, 1000] ms. Pose and twist are emitted together on the first eligible snapshot with their capture stamp. If snapshots coalesce, only the newest eligible pair is sent. |
| `mocapDropProbability` | Probability in [0, 1] of dropping a pose/twist pair together. Does not delay or drop MAVROS feedback. |
| `seed` | Unsigned 32-bit integer combined with the body namespace seed. Replaying the same delivered snapshot schedule with the same binary reproduces the draws. Generation changes and time rewinds flush old pairs and reset the streams. |
| `mavrosVelocityChildFrame` | Set to true for FS150 `map/base_link` pose and velocity headers. Both use one current sample stamp and velocity remains ENU. First install a controller that accepts this pair with `pose_source=simulation`. |

Other than the inherited position jitter, omitted errors and delay are zero.
The clocked fixture and loopback ROS test exercise the model. Run `ctest -R '^xsim_(experiment|telemetry_publication)$'` in a test
build, then `python3 tests/telemetry_rates_ros.py --xsim /path/to/xsim
--sensor-model-only` from this repository in an isolated ROS environment.
The wire test uses one stationary simulated vehicle and a private ROS master.

## Target returns and scene time

`scene.parameters.lidarBodyRadii` accepts a map from model IDs to positive
spherical proxy radii in meters, for example
`{"scout-mini":0.44,"mecanum-ugv":0.27,"fs150":0.34}`. These are trial
values. Set the target's `simpleLidar.bodyReturns` flag even when its own
scanner is disabled. The target's radius is used for range culling and
peer returns. An omitted radius retains 0.3 m. These spheres
affect observations only, independently of contact dynamics.

For a moving scene, use the scene adapter's `xsim`
profile. A stale state stamp within one document cannot rewind the last
accepted motion sample. The adapter's playback time can still reverse.
A new epoch or revision invalidates the cold geometry until restart.
