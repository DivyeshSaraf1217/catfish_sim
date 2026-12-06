# nemo_sim / catfish_sim — Agent Reference

## Identity & Repository Layout

- **Workspace:** `/home/divy/nemo_sim` (ROS 2 Jazzy).
- **Git repo:** `DivyeshSaraf1217/catfish_sim` (private, initialized at `/home/divy/nemo_sim`). Tracks `README.md`, `.gitignore`, `src/DRIFT.md`, and `src/rov_sim/`. Ignores `build/`, `install/`, `log/`, `src/stonefish_ros2/` (separate upstream clone of `patrykcieslak/stonefish_ros2` with `libpcl-all-dev` fix in `package.xml`), `src/mav.tlog*`, `src/mav.parm`, `src/.drift/`, and multi-hundred-MB CAD exports (`Catfish v1.2 Main Assem*`).
- **Packages in `src/`:**
  - `rov_sim` (`ament_python`): Catfish v1.2 scenario, launch, config, and thin protocol bridge/teleop nodes (`ardusub_bridge_node`, `teleop_relay_node`, `cli_teleop`).
  - `stonefish_ros2` (`ament_cmake`, C++17): ROS 2 wrapper for **Stonefish `1.6.0`** (`stonefish_simulator` GUI and `stonefish_simulator_nogpu` headless, `100.0 Hz` physics step). Defines `Int32Stamped`, `BeaconInfo`, `NEDPose`, `INS`, `DVLBeam`, `DVL`, and `ThrusterState`.
- **External runtime dependencies:**
  - ArduPilot SITL (`ardusub` binary) at `/home/divy/ardupilot` (custom 7-thruster mixer in `libraries/AP_Motors/AP_Motors6DOF.cpp` under `SUB_FRAME_CUSTOM`, `FRAME_CONFIG=7`).
  - Python venv at `/home/divy/venv-ardupilot` providing `pymavlink` and `MAVProxy`.

## Control & Communication Architecture

`rov_sim` intentionally owns **no** EKF, PID control, or motor mixing; ArduSub owns all of those. There is **no `mavros`**—command relay uses `pymavlink` directly:

1. **Stonefish ↔ `ardusub_bridge_node` ↔ ArduSub (`--model JSON`):**
   - `ardusub_bridge_node` binds a single non-blocking UDP socket on `0.0.0.0:9002`.
   - ArduSub (`SITL::JSON`) creates an unbound UDP socket (OS-assigned ephemeral port), sends 16-channel `servo_packet_16` (`<HHI16H`, magic `18458`) to `127.0.0.1:9002`, and **blocks in `JSON::recv_fdm()` waiting for JSON replies on that same ephemeral socket**.
   - **Critical invariant:** `ardusub_bridge_node` MUST capture `(ip, port)` from `recvfrom()` on `9002` and reply to that exact peer address (`self._ardusub_addr`). Sending to hardcoded port `9003` freezes ArduSub's main loop and starves MAVLink (`5760`/`5762`).
   - Sensor JSON includes `timestamp`, `imu.gyro`, `imu.accel_body`, `position` (NED), `quaternion` (`[w,x,y,z]`), `velocity` (rotated from body to `world_ned` via `quat_rotate_vector`), and `no_lockstep: true`.
   - Servo channels `0..6` (`1100..1900 µs`, trim `1500`) map linearly to `[-1.0, 1.0]` on `/catfish/thruster_setpoints` (`Float64MultiArray`).
2. **CLI / ROS 2 ↔ `teleop_relay_node` ↔ ArduSub (`pymavlink`):**
   - `catfish_sim.launch.py` prepends `~/venv-ardupilot/lib/python3.12/site-packages` to `teleop_relay_node`'s `PYTHONPATH` (preserving `ament` workspace `PYTHONPATH` so entry points still resolve).
   - `teleop_relay_node` connects to ArduSub `SERIAL1` at `tcp:127.0.0.1:5762` (avoiding `udpout:14550`, which collides with QGroundControl/MAVProxy). Uses a `50 ms` TCP socket probe before `mavutil.mavlink_connection()` so pymavlink doesn't block in its constructor if ArduSub isn't up yet.
   - `_drain_mavlink()` drains incoming telemetry inside `try/except OSError` during the `20 Hz` send timer so TCP buffers don't back up, logging `STATUSTEXT` and `COMMAND_ACK`.
   - Subscribes to `/catfish/cmd_vel` (`Twist` -> `MANUAL_CONTROL`, `0.5 s` stale watchdog to neutral), `/catfish/arm` (`Bool`), and `/catfish/mode` (`String`).
   - `cli_teleop` publishes latched `10 Hz` `Twist` commands plus `/catfish/arm` and `/catfish/mode` from raw TTY keypresses.

## Critical Physical & Simulation Invariants

1. **Coordinate frame (FRD, NOT CAD):**
   - Stonefish and ArduSub use **FRD** (`+X forward, +Y right, +Z down`; world `world_ned` has `+Z` down, seabed at `z = 30.0 m`, spawn at `z = 2.0 m`).
   - `config/vehicle_params.yaml` documents raw CAD measurements in **`+X right, +Y aft, +Z up`**. Never copy CAD coordinates/angles raw into `catfish_vehicle.scn`.
   - Conversion: `x_frd = -y_cad`, `y_frd = +x_cad`, `z_frd = -z_cad`.
2. **CCW propeller polarity (`inverted_setpoint`):**
   - In Stonefish, `<propeller right="false">` (CCW) reverses thrust direction for positive setpoints. `Thruster2`, `Thruster3`, and `Thruster6` (`right="false"`) MUST keep `inverted_setpoint="true"` so `+1.0` pushes along local `+X` and matches `AP_Motors6DOF.cpp` `SUB_FRAME_CUSTOM`.
3. **Compound hull mass & buoyancy (`catfish_vehicle.scn`):**
   - In Stonefish `<compound>` links, an `<external_part>` with `buoyant="false"` still contributes `volume * material_density` to total mass if `<mass>` is omitted (this previously caused `93.852 kg` sinking to seabed). Both `HullShell` (`12.5 kg`, `z=+0.01`) and `BuoyancyCore` (`3.0 kg`, `z=-0.01`) specify explicit `<mass>` totaling `15.500 kg` (`inertia: 0.134, 0.456, 0.352 kg·m²`).
   - `BuoyancyCore` (`0.32 × 0.25 × 0.20 m = 0.016 m³`) displaces `16.0 kg` water (`+0.5 kg` / `~4.9 N` positive buoyancy, `2 cm` CoB above CoG). Box size keeps all 7 thrusters (`T1..T7`) visible outside the hull mesh.
4. **Sea-level SITL home (`-L RATBeach` required for `ALT_HOLD`):**
   - Default `CMAC` (`alt = 584 m`) causes `AP_Baro_SITL::SimpleUnderWaterAtmosphere(-584 m)` to output negative pressure (`-57,619 hPa`). `AP_Baro::update()` resets non-positive `ground_pressure` every tick, pinning baro depth to `0.0 m` and destabilizing `ALT_HOLD`. Always launch `sim_vehicle.py` with a sea-level location (`-L RATBeach`, `alt = 0 m`), which yields `~1017–1022 hPa`.
5. **Tuned ArduSub parameters (`config/ardusub_catfish.parm`):**
   - Default BlueROV2 gains (`ATC_RAT_YAW_P=0.18`, `PSC_D_VEL_P=8.0`) cause yaw and depth limit-cycle oscillations on Catfish's compact inertia and `102 N` vertical thrust. `ardusub_catfish.parm` sets `FRAME_CONFIG=7`, softened `ATC_RAT_*`/`PSC_D_*`, `MOT_THST_HOVER=0.49`, and `ARMING_SKIPCHK=16776767`.
6. **Display / Launch defaults:**
   - `catfish_sim.launch.py` defaults to `gui:=true`, `window_res_x:=1920`, `window_res_y:=1120` (sized for the host's `3840×2400` 2× scaled Wayland display). Note Stonefish logs two benign `[ERROR] Failed to link program!` shader messages during ocean setup on Intel Mesa drivers while still rendering normally.
   - Always run `colcon build --packages-select rov_sim` after modifying `.scn`, `.yaml`, `.parm`, or launch files (installed into `install/rov_sim/share/rov_sim/`).

## Verified Behavior (Latest State)

- Single-thruster empirical pulses confirm all 7 thrusters (`T1..T7`) produce exact `SUB_FRAME_CUSTOM` surge/sway/heave/roll/pitch/yaw signs.
- Armed `STABILIZE` (4s hover + 2s surge/dive) and `ALT_HOLD` (at `-L RATBeach` with `ardusub_catfish.parm`) both hold attitude within `< 1°` and track depth cleanly.
- Real-hardware launch `launch/catfish_hw.launch.py` targets companion RPi (`uwu@192.168.1.10`) with `ros-jazzy-mavros`, `pymavlink`, `MAVProxy`, Holybro Pixhawk 6C (`/dev/ttyACM0`), and VectorNav VN-100S-CR (`/dev/ttyUSB0`, `115200` baud).
