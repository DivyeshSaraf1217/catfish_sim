# nemo_sim

## Identity

This is a ROS2 workspace for simulating an ROV (remotely operated vehicle) in an underwater/marine environment using the Stonefish simulation library. The workspace (`/home/divy/nemo_sim/src`) contains two packages:

- `rov_sim` — the ROV-specific simulation package (ament_python build). Its `package.xml` description is still a placeholder (`TODO: Package description`), so its actual scope (vehicle model, control nodes, sim config) isn't documented yet — check its source tree directly rather than assuming.
- `stonefish_ros2` — the ROS2 interface layer around the Stonefish marine simulation library (C++, ament_cmake), currently targeting Stonefish `1.6.0`.

The presence of `NEDPose`, `INS`, `DVLBeam`, and `BeaconInfo` messages confirms this is a underwater navigation stack: NED (North-East-Down) position reporting, inertial navigation system (INS) fusion, Doppler Velocity Log (DVL) beams, and acoustic beacon-based positioning — all standard underwater dead-reckoning/localization sensors.

## Stack

- ROS2, mixed build types: `rov_sim` is `ament_python`, `stonefish_ros2` is `ament_cmake` (C++17).
- Simulator: **Stonefish** (external library dependency, version pinned to `1.6.0` via `find_package(Stonefish REQUIRED 1.6.0)`).
- `stonefish_ros2` depends on: `rclcpp`, `ament_index_cpp`, `std_srvs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `visualization_msgs`, `pcl_conversions`, `image_transport`, `tf2`, `tf2_ros`, `rosidl_default_generators`.
- CMake policies `CMP0074` and `CMP0144` are explicitly set to `NEW` — relevant if you hit `find_package` path-hint warnings when bumping CMake versions.
- Compiler warnings are strict: `-Wall -Wextra -Wpedantic` on GCC/Clang builds.

## Custom messages (stonefish_ros2)

Defined via `rosidl_generate_interfaces` in `stonefish_ros2/CMakeLists.txt`:

```
msg/Int32Stamped.msg
msg/BeaconInfo.msg
msg/NEDPose.msg
msg/INS.msg
msg/DVLBeam.msg
```

These map directly to underwater nav sensor models in Stonefish: `NEDPose` for North-East-Down position/orientation output, `INS` for inertial nav solution, `DVLBeam` for per-beam Doppler velocity log data, `BeaconInfo` for acoustic positioning beacons.

## Launch files

Two launch entry points in `stonefish_ros2/launch/`, both launching a `Node` from package `stonefish_ros2` under namespace `stonefish_ros2`:

- `stonefish_simulator.launch.py` → executable `stonefish_simulator` (GPU-rendered). Arguments passed positionally: `simulation_data`, `scenario_desc`, `simulation_rate` (default `100.0`), `window_res_x` (default `800`), `window_res_y` (default `600`), `rendering_quality` (default `high`).
- `stonefish_simulator_nogpu.launch.py` → executable `stonefish_simulator_nogpu` (headless/no-GPU). Only takes `simulation_data`, `scenario_desc`, `simulation_rate` (default `100.0`) — no window/rendering args, since there's no display.

Both `simulation_data` and `scenario_desc` default to empty strings — they must be supplied by the caller (they're the paths to Stonefish's simulation data directory and scenario XML description, respectively, based on how Stonefish's simulator binary is invoked).

Simulation rate defaults to `100.0` Hz for both variants — this is the physics/sim step rate, not necessarily a sensor publish rate.

## Debugging

- The GPU launch file has a commented-out `prefix=['xterm -e gdb -ex run --args']` line on the `stonefish_simulator_node` — uncomment this when you need to debug a crash inside the Stonefish simulator binary itself (segfaults in the renderer or physics engine are the likely target, given this is a C++ node wrapping a native sim library).
- When the simulator fails to start, check that `simulation_data` and `scenario_desc` are actually set — both default to empty strings and the node will not have sane behavior without them.
- If you hit GPU-related launch failures (no display, no GPU, headless CI), use `stonefish_simulator_nogpu.launch.py` instead of the GPU variant.

## Recent Session Notes

Findings from the latest live launch verification session:

1. `catfish_vehicle.scn` had a malformed XML comment containing a double-hyphen (`--`) inside the text, which broke the XML parser — fixed by rewording the comment to avoid the double-hyphen sequence.
2. `catfish_vehicle.scn`'s root element had to be wrapped in a `<scenario>` tag (with `<robot>` nested inside) to match Stonefish's expected `<include>` structure, mirroring the reference pattern used in `girona500auv_full.scn`.
3. After rebuilding, the full stack — Stonefish headless sim, `ardusub_bridge_node`, and `teleop_relay_node` — launches cleanly, and all topics publish real data.
4. The vehicle's built Hull mass came out to 93.85 kg, not the ~16 kg net buoyancy assumed in the scenario comment, causing it to sink from 2m to near the 30m seabed within 30 seconds — buoyancy/mass needs tuning in `catfish_vehicle.scn`.
5. ArduSub SITL is built and available at `/home/divy/ardupilot` with MAVProxy/pymavlink present; the previously reported MAVLink UDP port 14550 conflict has since been resolved — ArduSub SITL and MAVProxy are now confirmed connected over `tcp:5760` and broadcasting MAVLink on `udp:127.0.0.1:14550` (a broken terminal-wrapper script that was silently killing SITL/MAVProxy launches was found and bypassed).
6. The full pipeline (Stonefish headless sim → `ardusub_bridge_node` → ArduSub SITL → MAVProxy → `teleop_relay_node`) has been confirmed running end-to-end as real background OS processes (verified via `ps aux`, not just `ros2 node list`), with `/catfish/odometry` actively publishing live pose/twist data.
7. These processes run headless and in the background by design: `stonefish_simulator_nogpu` intentionally has no render window (it's the no-GPU/headless launch variant, chosen because the workstation's Intel Iris Xe iGPU is not a reliable target for Stonefish's OpenGL rendering), and none of the nodes are attached to a visible terminal window since they were started as background shell processes rather than in a terminal opened by the user — so seeing no window or terminal for these nodes is expected, not a failure.
8. The buoyancy/mass mismatch in `catfish_vehicle.scn` (hull mass ~93.85 kg vs ~16 kg assumed net buoyancy) is still unresolved as of this session — the vehicle remains resting at z ~29.85m near the 30m seabed instead of floating, and this is the next concrete thing to fix.