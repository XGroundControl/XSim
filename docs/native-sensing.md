# Configure a scanner

Set `robots[].binding.simulationSensors.simpleLidar` in the frozen
[example](../config/example.json). Omission or `false` disables the
scanner. `true` enables the defaults. An object must set `enabled`.

```json
{
  "enabled": true,
  "mode": "raycast",
  "scanFrame": "body_attached",
  "rateHz": 10,
  "rangeMeters": 20,
  "hFovDeg": 360,
  "vFovDeg": 30,
  "hRes": 360,
  "vRes": 32,
  "publishBeams": true
}
```

| Mode | Defaults and limits |
| --- | --- |
| `raycast` | First return. Horizontal and vertical limits are 360° and 180°. The grid defaults to 360 × 32 over 360° × 30°. |
| `depth_frustum` | Pinhole depth. Defaults to 160 × 120 over 90° × 60°. Both fields of view must be below 180°. The two axes set independent focal lengths. |
| `penetrating` | CPU surface samples with 0.1 m spacing. Endpoints may pass through obstacles. Grid size does not determine the point count. |

A zero numeric binding selects the corresponding default. Use positive
rates up to 100 Hz, ranges up to 200 m and grid dimensions from 2 to
4,096. These are input limits. Large scans consume memory and can exceed
the output budget. `scanFrame` selects `body_attached` or `world_aligned`
directions. Points are always in world coordinates. The ROS topic is
`/<name>/simple_lidar/points`. On CPU, `publishBeams` also produces
`beams` or `penetrating_beams` under the same prefix. Depth produces a
point scan. XSim supplies no camera or 2D LaserScan driver.

`bridge_equivalent`, `heading_cone_crop` and `heading_halfspace_crop`
are penetrating presets. The first defaults to 8 m and the others to
5 m. Heading crops require body-attached directions. For peer returns
set `bodyReturns` on the target, even if its own scanner is off.
See [body sizes and measurement errors](../README.md#target-returns-and-scene-time).

## Defaults and ownership

In 1.4.0-11 a raycast grid defaults to 32 rows on all backends. Previously
`auto` used 30 while `cpu` used 32. Set `vRes` to 30 to request that
layout. The frozen input adds no GPU-only 0.1 m blind zone. Explicit
depth dimensions now set the actual image grid and vertical FOV controls
the vertical focal length. Recheck scan layouts before comparing runs.

Each native scan retains its frame, scene revision, pose and simulation
stamp. Moving obstacles require ROS `/xgc_scene/snapshot` and
`/xgc_scene/state`. An invalidated document requires a restart.
With `sceneAsset.pointCloud`, the scene adapter owns point-only and
penetrating scans. XSim can still produce complete grid beams from
compiled geometry. Missing adapters cannot be replaced by a backend flag.

The snapshot cadence bounds scans. Under pressure, a worker keeps the
latest pending sample, backs off the rate and gradually recovers.
It keeps the configured resolution. See [measurement](reference.md#measure-delivery).
Admission defaults to 10,000 ms. Set `--sensor-init-timeout-ms` from 1
to 600,000. A late sensor cannot join the roster. An in-flight calculation
or driver call can still delay shutdown.

## Optional hardware build

The packaged service uses CPU for both `cpu` and `auto`. An explicit
`gpu` native scan fails on a CPU build. The source option below requires
EGL and OpenGL development files, a surfaceless OpenGL 4.3 hardware
device and a supported driver. No display server is needed.

```bash
cmake -S src/xsim -B build/compute -DCMAKE_BUILD_TYPE=Release \
  -DFS150_ASSET_SOURCE_ROOT="$PWD/.xgc2/build-inputs/fs150" \
  -DXSIM_ROS=OFF -DXSIM_LIDAR_COMPUTE=ON -DXSIM_TESTS=ON
cmake --build build/compute --parallel 2
(cd build/compute && ctest --output-on-failure -R '^(xsim_lidar_path|lidar_semantics)$')
```

These two tests explicitly use Mesa llvmpipe. On a GPU workstation,
use `build/compute/xsim_lidar_path_test --seconds 10` to compare eight
robots' observations against the CPU reference through the XSim
sensor system. The benchmark reports eight-plant frame latency and
mismatches. It rejects software renderers. It does not measure ROS delivery.

In the accelerated build, set `scene.parameters.pointCloudBackend` to
`gpu` or use `acceleration` on a scanner. A scanner override wins, including
`auto`. One dedicated worker owns the graphics context and serves all GPU
scanners. It supports first returns for boxes, spheres, cylinders, capsules,
ellipsoids, convex solids and spherical peers. Mesh scans, penetrating mode
and frozen `publishBeams` requests require CPU. A scan may contain at
most 4,000,000 beams, subject to device limits. Unsupported requests
fail without switching engines. `--validate` cannot verify device access,
shader compilation, memory or hardware geometry preparation. Check the
actual `backend`, `vendor`, `renderer` and `errors` in server diagnostics.
