# Choose a runtime

Begin with the [three-plant example](../README.md#first-run). The same
[frozen Session](../config/example.json) works for the whole station and
for a single simulated slot. Its [scene](../config/scene.json) adds one
box for scanning. Coordinates use metres, seconds and radians.

| Owner | Selection | What runs |
| --- | --- | --- |
| Calling C++ application | `XSIM_WORLD_ONLY=ON`, link `XSim::World` | One process. The caller supplies commands, steps dynamics and consumes frames. No background scheduler, RPC, sensors or ROS. |
| Standalone service on a simulation workstation | Omit `--slot` | One process for the station's simulated plants. One world, one scene and one simulation clock. |
| XRoboPod or onboard Agent | One process with `--slot ID` per simulated robot | Each process selects exactly one simulated plant. Separate clocks, management sockets, process lifetimes and scene copies. |
| Mixed physical and simulated Session | `runMode=hybrid` | Ordinary selection skips physical rows. A physical row cannot be selected as a simulated slot. No automatic injection of real poses, collisions or sensor data. |
| HIL configuration | `--validate --hil --slot ID` | A virtual FS150 plant for one physical PX4 slot. Validation checks the onboard binding offline. Hardware, transport, timing and flight readiness require separate verification. |

The simulator does not launch XRoboPod, Agent, ROS master or a board
driver. The supervisor owns placement and access to files. A shared
`--phase-t0 NS` aligns sensor and telemetry deadlines to a nonnegative
nanosecond origin. It cannot synchronize hosts, couple worlds or exchange
peer poses. Run plants together if they must see each other's body proxies.

## Service and I/O

Pass one flat JSON object on stdin, then close the stream. The input
limit is 8 MiB and 2,048 roster rows. The process samples its own start
epoch. Run, target and slot IDs accept 1 to 128 ASCII letters, digits or
`._:-`. Each selected row has `binding.id=slotId` and matching absolute
namespace segments. Set `applyModelDynamics=true` for a simulated plant.
Use `px4_multirotor` with `fs150`, `scout_mini` with `scout-mini` or
`mecanum_ugv` with `mecanum-ugv`. Central rows require a station execution
host. A nonempty `--scene-file` overrides `sceneAsset.sceneFile`. Supply
a compiled `xgc2.scene.compiled.v1` JSON file in the world frame. A
default ground plane sets contact height. It adds no scanner obstacle.

All service modes retain [Simulation v1](contracts/simulation-v1.md)
over a local Unix socket. Give each process an absolute socket path under
an existing, private directory owned by the caller (mode 0700, no symlinks).
Discover the instance with `GET /v1/describe`. Bind subsequent requests
to this instance. Read `GET /v1/world` for entities and diagnostics.
Re-discover after a restart. The executable's `--describe` is offline.

| `--io-mode` | Data path |
| --- | --- |
| `auto` | ROS when compiled, otherwise `none`. A missing master does not switch modes. |
| `none` | Headless service. Scans contribute to counters. No ROS messages or SHM buffers. |
| `shm` | Linux shared-memory state and commands. No ROS or cloud payloads. |
| `ros` | ROS 1 telemetry, scanner output and controls. Requires a ROS build. |
| `hybrid` | ROS and SHM in one process. Choose one command writer per plant. Independent of the Session's `runMode`. |

Using `sim` and `cfg` from the first run, start a single slot with SHM

```bash
runtime=$(mktemp -d)
"$sim" --experiment-stdin --run-id demo --target-id pod-1 --slot air-1 \
  --socket "$runtime/world.sock" --io-mode shm --shm-name "demo-air-$$" \
  --scene-file "$cfg/scene.json" < "$cfg/example.json"
```

Use a distinct SHM name per service on the same host and IPC namespace.
The default is `/xsim_RUN` with the run ID substituted. Creation fails
if the name exists. After a crash, choose a fresh name. Plant names are
limited to 31 bytes for SHM. Source consumers use `xsim::ShmClientView`
in `io/shm/shm_io.hpp`. Poll `read_state` for a new `stamp_ns`. The latest
value can replace intermediate samples. `active_count()` is the allocated
slot bound. New entities get new indices, even after removal. Check
`publication.active_entities` for the last published population in
`shm` mode. In `hybrid` mode, SHM diagnostics appear under
`publication.primary` and ROS under `publication.secondary`.
The service allocates the larger of 1,024 slots and the initial count
plus 64. Use a fresh process for repeated roster turnover.

For ROS, source Noetic and use an isolated ROS master. For example,
start `roscore -p 11431` in a separate terminal, then run

```bash
runtime=$(mktemp -d)
mkdir -m 700 "$runtime/home" "$runtime/log"
export ROS_HOME="$runtime/home" ROS_LOG_DIR="$runtime/log"
export ROS_MASTER_URI=http://127.0.0.1:11431 ROS_IP=127.0.0.1
unset ROS_HOSTNAME ROS_NAMESPACE
"$sim" --experiment-stdin --run-id demo --target-id station \
  --socket "$runtime/world.sock" --io-mode ros \
  --scene-file "$cfg/scene.json" < "$cfg/example.json"
```

Central ROS sets `/use_sim_time` and publishes `/clock`. Slot processes
start against wall time, publish no `/clock` and leave the master setting
alone. Use separate graphs for different clock domains. Check ROS readiness
and subscriber counts before recording. A listening socket alone cannot
confirm telemetry. A replaced master ends the binding.

For HIL preflight only, use a frozen `experimentType=onboard` Session
with a physical PX4 slot and a nonempty, non-local Agent target. Use
`--validate --experiment-stdin --hil --slot air-1`. The local plant uses
XSim even if the surrounding scene uses Gazebo. Omit `sensorModel` in
mixed or physical sessions. Validation opens no endpoint or device.

## Set timing

Edit `scene.parameters` before freezing the Session. All periods are
positive integer milliseconds representable in nanoseconds.

| Parameter | Default | Effect |
| --- | --- | --- |
| `modelStepMs` | 1 | Nominal physics step, 1 to 10 ms. Continuous execution follows a steady clock. |
| `outputPeriodMs` | 5 | Snapshot grid, nominally 200 Hz. Prefer a multiple of the model step. |
| `commandPollMs` | 5 | Poll interval for pending inputs. An idle queue sleeps. This is neither a controller period nor a latency guarantee. |
| `telemetryRatesHz` | See below | Per-group ROS deadlines, positive and at most 1,000 Hz. |
| `pointCloudBackend` | `auto` | Default for [native scanners](native-sensing.md). A per-scanner choice wins. |

The real-time scheduler can take up to eight steps per catch-up batch.
It increases its scheduling period under sustained load, up to 10 ms,
and recovers gradually. Unaligned steps can cross an output deadline.
Snapshots can coalesce. Check `last_dt_ns`, `scheduling_period_ns`,
`clock_degradations`, `lag_ns`, `realtime_rtf` and `output_misses`.
At 5 ms per snapshot a 125 Hz periodic stream can alternate between 5
and 10 ms intervals. Missed deadlines do not generate a burst of history.

| ROS group | Default Hz | Producers and topics relative to the plant |
| --- | ---: | --- |
| `localization` | 125 | All plants, `pose` and `twist` unless overridden |
| `local` | 100 | FS150, `mavros/local_position/{pose,velocity_local,odom}` |
| `imu` | 100 | FS150 `mavros/imu/data` and Mecanum `imu` |
| `imu_raw` | 30 | FS150 `mavros/imu/data_raw` and Scout `imu/data_raw` |
| `state`, `extended_state` | 1 each | FS150 MAVROS state topics, also on changes |
| `target` | 10 | FS150 `mavros/setpoint_raw/target_attitude` |

## Measure delivery

`--measure-ms` accepts 100 to 600000 ms. It counts from world start,
including startup and pauses. A short window can include an initial
frame. `complete` means the interval elapsed. An early stop, sensor errors,
ROS worker errors or a missing ROS peer at the end give a nonzero exit. A static
scanner can reuse bytes, so compare `scans`, `computed_scans` and
`cache_hits`. The `published` counter counts payloads taken by a consumer.
A subscriber may receive fewer. `observed_rate_hz` smooths successive
scan stamps in simulation time.

For an ongoing run, subtract two `diagnostics` snapshots. Divide changes
in `steps`, `output_frames` and per-sensor `scans` by the change in
`elapsed_wall_ns` times 1e-9. Keep the instance and generation fixed.
For delivery, count distinct SHM stamps or actual ROS callbacks over a
steady-clock interval. Compare source stamps to detect gaps. Inspect
`misses`, `throttled_samples`, `rate_degradations`, `errors` and
`publication` when rates drop.

From a test build directory, run `ctest -V -R '^xsim_service_modes$'`.
It uses a local master in ROS builds and writes `service-modes.json`.
One two-core CPU run measured the following after warmup with the example
wall, one scanner, three plants and no GUI. Counts vary with contention.

| Window | Observations | Wall rate |
| --- | --- | ---: |
| Central ROS, 2.102 s | 421 clock, 263 UAV pose | 200.33 and 125.15 Hz |
| Same window | 210 IMU, 63 raw IMU, 21 point clouds | 99.93, 29.98 and 9.99 Hz |
| Central SHM, 2.001 s | 400 distinct snapshots per plant | 199.95 Hz |
| Two independent slot services, hybrid, 2.100 s | 262 UAV poses, 263 Scout poses | 124.76 and 125.23 Hz |
| Headless, 2.101 s, 20 ms output, 100 Hz scanner request | 105 server scans, 105 throttled samples | 49.97 Hz |

These are short local observations. The last row measures output-grid
saturation. For capacity planning, repeat with the intended scene,
number of robots, transports and recording load.
