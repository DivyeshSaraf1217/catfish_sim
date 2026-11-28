# Catfish v1.2 ROV Simulation (`catfish_sim`)

ROS 2 Jazzy workspace for simulating the **Catfish v1.2** 7-thruster vectored ROV in **Stonefish 1.6** bridged to **ArduSub SITL (`--model JSON`)**.

## Architecture

- **Stonefish (`stonefish_ros2`)** simulates rigid-body hydrodynamics, positive buoyancy (`15.5 kg` hull mass vs `16.0 kg` displaced water), T200 thruster forces, and raw sensors (IMU, pressure, DVL, ground-truth odometry).
- **ArduSub SITL (`--model JSON`)** runs ArduPilot's EKF, flight modes (`MANUAL`, `ALT_HOLD`, `STABILIZE`), PID loops, and `AP_Motors6DOF` (`SUB_FRAME_CUSTOM`).
- **`rov_sim`** bridges the two without duplicating control/mixing logic:
  - `ardusub_bridge_node`: Listens on UDP `0.0.0.0:9002` for ArduSub's `servo_packet_16` PWM frames (publishing `/catfish/thruster_setpoints`) and replies directly to ArduSub's JSON-SITL source port with Stonefish truth (`/catfish/imu`, `/catfish/odometry`).
  - `teleop_relay_node`: ROS 2 `/catfish/cmd_vel`, `/catfish/arm`, and `/catfish/mode` -> ArduSub MAVLink (`tcp:127.0.0.1:5762` by default).
  - `cli_teleop`: Interactive terminal keyboard controller for driving, arming/disarming, and switching flight modes.

## Prerequisites

- ROS 2 Jazzy + [Stonefish 1.6.0](https://github.com/patrykcieslak/stonefish)
- `stonefish_ros2` cloned into `src/stonefish_ros2`
- ArduPilot SITL (`ardusub`) + `pymavlink` in `~/venv-ardupilot`

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rov_sim
```

## Running the Simulation (3 Terminals)

1. **Start ArduSub SITL in JSON mode** (connects physics to Stonefish over UDP 9002 and loads tuned Catfish PIDs):
   ```bash
   cd ~/ardupilot
   Tools/autotest/sim_vehicle.py -v ArduSub -f vectored --model JSON \
     --add-param-file=~/nemo_sim/src/rov_sim/config/ardusub_catfish.parm --map --console
   ```
2. **Launch Stonefish GUI + ROS 2 bridge & teleop relay**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/nemo_sim/install/setup.bash
   ros2 launch rov_sim catfish_sim.launch.py
   ```
   *(Pass `gui:=false` for headless mode.)*
3. **Control Catfish from the CLI**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/nemo_sim/install/setup.bash
   ros2 run rov_sim cli_teleop
   ```
   Keys: `w/s` surge, `a/d` sway, `r/f` heave, `q/e` yaw, `x` neutral, `1/0` arm/disarm, `m/h/b` modes (`MANUAL`/`ALT_HOLD`/`STABILIZE`), `+/-` thrust scale.

## Tuning Mass & Buoyancy

Edit `src/rov_sim/scenarios/catfish_vehicle.scn`:
- Both `HullShell` (`12.5 kg`) and `BuoyancyCore` (`3.0 kg`) specify explicit `<mass>` values (`15.5 kg` total).
- `BuoyancyCore` (`0.2 x 0.2 x 0.4 m` = `0.016 m^3`) displaces `16.0 kg` of water at `1000 kg/m^3`, giving `+0.5 kg` (~`4.9 N`) positive buoyancy.
- Rebuild `rov_sim` after editing (`colcon build --packages-select rov_sim`) since `colcon` installs `scenarios/*.scn` into `install/`.
