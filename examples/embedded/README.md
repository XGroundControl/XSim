<!-- SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0 -->
# Drive the plant from C++

Build this source example with CMake 3.16+, C++17, Python 3, Eigen, XGC
Math control and geometry headers, XGC Chassis Hold core and the FS150
asset source. The Focal Chassis Hold package also locates XRPC HTTP
at configure time. The example opens no endpoint. All three plant models
build together.
From the XSim source root, run

```sh
cmake -S examples/embedded -B build/embed -DCMAKE_BUILD_TYPE=Release \
  -DFS150_ASSET_SOURCE_ROOT="$PWD/.xgc2/build-inputs/fs150"
cmake --build build/embed --parallel 2
(cd build/embed && ctest -V)
```

To build this example outside the checkout, also pass
`-DXSIM_SOURCE_DIR=/path/to/XSim`. In your own CMake project, use the
`XSIM_WORLD_ONLY` setting and `add_subdirectory` call from
[CMakeLists.txt](CMakeLists.txt), then link your target to `XSim::World`.
Rebuild the consumer with the source and model inputs. The runtime package
does not install a C++ SDK.

[main.cpp](main.cpp) commands a Mecanum chassis at 0.5 m/s. It checks
1,000 steps, 200 frames and 0.5 m of travel in one simulated second.
`wall_ns` measures the loop with a steady clock. The caller sets the pace.

- Keep each `xsim::EmbeddedWorld` on one thread. Pass a positive epoch,
  a fixed step (1 µs to 20 ms) and a positive output period in nanoseconds.
- `add` enables a plant and returns a world-local key. `set_velocity`
  accepts body forward and left speed in m/s and yaw rate in rad/s.
  Scout ignores lateral speed. FS150 can step unarmed. Use the native
  `xsim::World` command interface for flight control. Rejected commands
  throw an exception.
- `step()` advances once. It returns an immutable frame at the first step
  reaching or crossing each output deadline, at most one per step. Check
  `frame->stamp` for actual simulation time. Release frames promptly.
  Holding all 16 buffers drops outputs and increments
  `metrics().output_misses`. `capture()` copies current state on demand.
- This mode runs plant dynamics in the caller. For sensor workers, ROS,
  shared memory and RPC, use the standalone service.
