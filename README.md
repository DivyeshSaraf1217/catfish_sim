# Catfish v1.2 ROV Simulation (`catfish_sim`)

ROS 2 Jazzy workspace for simulating the **Catfish v1.2** 7-thruster vectored ROV in **Stonefish 1.6** bridged to **ArduSub SITL (`--model JSON`)**.

## Architecture

- **Stonefish (`stonefish_ros2`):** Rigid-body physics, hydrodynamic drag, positive buoyancy (`15.5 kg` hull mass vs `16.0 kg` displaced water), 7× Blue Robotics T200 thrusters, and simulated sensors (IMU, pressure, DVL, ground-truth odometry).
- **ArduSub SITL (`--model JSON`):** Runs ArduPilot's EKF3 state estimator, flight modes (`MANUAL`, `STABILIZE`, `ALT_HOLD`), attitude/depth PID loops, and `AP_Motors6DOF` (`SUB_FRAME_CUSTOM`, `FRAME_CONFIG=7`).
- **`rov_sim` ROS 2 Package:** Thin protocol bridge and teleop layer (no control or mixing logic):
  - `ardusub_bridge_node`: Listens on UDP `0.0.0.0:9002` for ArduSub's 16-channel `servo_packet_16` PWM frames (publishing normalized `[-1, 1]` setpoints on `/catfish/thruster_setpoints`) and replies directly to ArduSub's JSON-SITL ephemeral UDP port with `/catfish/imu` and `/catfish/odometry` truth state.
  - `teleop_relay_node`: Relays `/catfish/cmd_vel`, `/catfish/arm`, and `/catfish/mode` to ArduSub over MAVLink (`tcp:127.0.0.1:5762` by default).
  - `cli_teleop`: Interactive terminal keyboard controller for arming, switching modes, and driving all 4 teleop axes.

## Prerequisites

- ROS 2 Jazzy + [Stonefish 1.6.0](https://github.com/patrykcieslak/stonefish)
- `stonefish_ros2` cloned into `src/stonefish_ros2`
- ArduPilot SITL (`ardusub`) + `pymavlink` in `~/venv-ardupilot`

## Build

```bash
cd ~/nemo_sim
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rov_sim
```

## Startup Commands (3 Terminals)

1. **Terminal 1 — Start ArduSub SITL (`--model JSON` at sea-level):**
   > **Important:** Pass a sea-level location (`-L RATBeach`, `alt = 0 m`). ArduSub's default `CMAC` location (`alt = 584 m`) causes `AP_Baro_SITL` to generate negative underwater pressure (`-57,619 hPa`), which pins baro depth to `0 m` and destabilizes `ALT_HOLD`.
   ```bash
   cd ~/ardupilot
   Tools/autotest/sim_vehicle.py -v ArduSub -f vectored --model JSON -L RATBeach \
     --add-param-file=/home/divy/nemo_sim/src/rov_sim/config/ardusub_catfish.parm --map --console
   ```

2. **Terminal 2 — Launch Stonefish 3D GUI + ROS 2 bridge & teleop relay:**
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/nemo_sim/install/setup.bash
   ros2 launch rov_sim catfish_sim.launch.py
   ```
   Useful launch arguments:
   - `gui:=false` — run headless (`stonefish_simulator_nogpu`)
   - `window_res_x:=1920 window_res_y:=1120` — adjust Stonefish window size

3. **Terminal 3 — Control Catfish via CLI:**
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/nemo_sim/install/setup.bash
   ros2 run rov_sim cli_teleop
   ```
   Keybindings:
   - `1` / `0` : Arm / Disarm thrusters
   - `m` / `b` / `h` : `MANUAL` / `STABILIZE` / `ALT_HOLD` (depth hold)
   - `w` / `s` : Surge forward / backward
   - `a` / `d` : Sway left / right
   - `r` / `f` : Heave up / down
   - `q` / `e` : Yaw left / right
   - `x` or `Space` : Stop (neutral all axes)
   - `+` / `-` : Adjust thrust scale (`10%..100%`)

## ROS 2 Nodes & Topics

- **`/stonefish_ros2/stonefish_simulator`** (or `stonefish_simulator_nogpu`):
  - Subscribes: `/catfish/thruster_setpoints` (`std_msgs/Float64MultiArray`, 7 values in `[-1, 1]`)
  - Publishes: `/catfish/imu` (`sensor_msgs/Imu`), `/catfish/odometry` (`nav_msgs/Odometry`), `/catfish/pressure` (`sensor_msgs/FluidPressure`), `/catfish/dvl` (`stonefish_ros2/DVL`), `/catfish/dvl/range` (`sensor_msgs/Range`), `/catfish/thruster_state` (`stonefish_ros2/ThrusterState`), `/tf`
- **`/ardusub_bridge_node`**:
  - Subscribes: `/catfish/imu`, `/catfish/odometry`
  - Publishes: `/catfish/thruster_setpoints`
  - UDP `9002`: Receives `servo_packet_16` from ArduSub and replies with sensor JSON
- **`/teleop_relay_node`**:
  - Subscribes: `/catfish/cmd_vel` (`geometry_msgs/Twist`), `/catfish/arm` (`std_msgs/Bool`), `/catfish/mode` (`std_msgs/String`)
  - MAVLink (`tcp:127.0.0.1:5762`): Sends `MANUAL_CONTROL`, `MAV_CMD_COMPONENT_ARM_DISARM`, and `SET_MODE`
- **`/cli_teleop_node`**:
  - Publishes: `/catfish/cmd_vel`, `/catfish/arm`, `/catfish/mode`

## Tuning Mass, Buoyancy & PIDs

- **Mass & Buoyancy ([`src/rov_sim/scenarios/catfish_vehicle.scn`](src/rov_sim/scenarios/catfish_vehicle.scn)):** `HullShell` (`12.5 kg`) + `BuoyancyCore` (`3.0 kg`) = `15.5 kg` total mass vs `0.016 m^3` displaced water (`16.0 kg`) -> `+0.5 kg` (`~4.9 N`) positive buoyancy. Rebuild `rov_sim` after edits.
- **ArduSub PIDs ([`src/rov_sim/config/ardusub_catfish.parm`](src/rov_sim/config/ardusub_catfish.parm)):** Adjust `ATC_RAT_*` (attitude rates) and `PSC_D_*` (depth hold).
