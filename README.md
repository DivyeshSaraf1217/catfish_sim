# Catfish v1.2 ROV Simulation (`catfish_sim`)

ROS 2 Jazzy simulation workspace for the **Catfish v1.2** 7-thruster vectored ROV, combining **Stonefish 1.6** underwater physics with **ArduSub SITL (`--model JSON`)** and a lightweight `pymavlink` teleop stack.

---

## Architecture

ArduSub owns **all** state estimation (EKF3), flight modes (`MANUAL`, `STABILIZE`, `ALT_HOLD`), PID loops, and 6-DOF motor mixing (`SUB_FRAME_CUSTOM`, `FRAME_CONFIG=7`). The `rov_sim` ROS 2 package acts strictly as a thin protocol bridge and CLI teleop interface (no `mavros` required):

```
[Terminal 3: cli_teleop_node]
   │  /catfish/cmd_vel (Twist), /catfish/arm (Bool), /catfish/mode (String)
   ▼
[teleop_relay_node] ──pymavlink (tcp:5762)──▶ [ArduSub SITL (--model JSON)]
                                                 │  EKF3 + PIDs + AP_Motors6DOF
                                                 │  (SUB_FRAME_CUSTOM, FRAME_CONFIG=7)
                                                 ▼  UDP servo_packet_16 (port 9002)
                                         [ardusub_bridge_node]
                                            ▲           │
          /catfish/imu, /catfish/odometry   │           │  /catfish/thruster_setpoints
          (replied to ArduSub UDP src port) │           ▼  (Float64MultiArray x7, [-1..1])
                                      [Stonefish Simulator]
                                      (catfish_world.scn + catfish_vehicle.scn)
```

---

## Dependencies & Prerequisites

1. **OS & ROS 2:** Ubuntu 24.04 with **ROS 2 Jazzy** (`/opt/ros/jazzy`) and `colcon`.
2. **Stonefish `1.6.0` & `stonefish_ros2`:**
   - [Stonefish 1.6.0](https://github.com/patrykcieslak/stonefish) installed system-wide (headers in `/usr/local/include/Stonefish`, data in `/usr/local/share/Stonefish`).
   - [`stonefish_ros2`](https://github.com/patrykcieslak/stonefish_ros2) cloned into `src/stonefish_ros2` (note: on Ubuntu 24.04, `package.xml` uses `libpcl-all-dev`).
3. **ArduPilot SITL (`ardusub`):**
   - Built at `~/ardupilot` (`./waf configure --board sitl && ./waf sub`).
4. **Python environment for `pymavlink` & `MAVProxy`:**
   - Virtualenv at `~/venv-ardupilot` containing `pymavlink` and `MAVProxy` (`catfish_sim.launch.py` automatically adds `~/venv-ardupilot/lib/python3.12/site-packages` to `teleop_relay_node`'s `PYTHONPATH`).
5. **Optional:** `QGroundControl` (listens on `udp:14550`, fed by `sim_vehicle.py`'s MAVProxy `--out`).

---

## Build

```bash
cd ~/nemo_sim
source /opt/ros/jazzy/setup.bash
colcon build
```

For quick rebuilds after editing `rov_sim` Python, launch, `.parm`, or `.scn` files:
```bash
colcon build --packages-select rov_sim
```

---

## Startup Commands (3 Terminals)

### Terminal 1 — Start ArduSub SITL (`--model JSON` at sea-level)
> **Important:** Always pass a sea-level location (`-L RATBeach`, `alt = 0 m`). ArduSub's default `CMAC` location (`584 m`) generates negative simulated underwater pressure (`-57,619 hPa`), which pins barometer depth to `0 m` and breaks `ALT_HOLD`.

```bash
cd ~/ardupilot && Tools/autotest/sim_vehicle.py -v ArduSub -f vectored --model JSON -L RATBeach --add-param-file=/home/divy/nemo_sim/src/rov_sim/config/ardusub_catfish.parm --map --console
```

### Terminal 2 — Launch Stonefish 3D GUI + ROS 2 Bridge & Teleop Relay
```bash
source /opt/ros/jazzy/setup.bash && source ~/nemo_sim/install/setup.bash && ros2 launch rov_sim catfish_sim.launch.py
```
Optional launch arguments:
- `gui:=false` — run headless (`stonefish_simulator_nogpu`)
- `window_res_x:=1920 window_res_y:=1120` — customize Stonefish window size
- `simulation_rate:=100.0` — physics step rate in Hz

### Terminal 3 — Control Catfish via CLI
```bash
source /opt/ros/jazzy/setup.bash && source ~/nemo_sim/install/setup.bash && ros2 run rov_sim cli_teleop
```
Keybindings:
- `1` / `0` : Arm / Disarm thrusters
- `m` / `b` / `h` : Switch mode (`MANUAL` / `STABILIZE` / `ALT_HOLD`)
- `w` / `s` : Surge forward / backward
- `a` / `d` : Sway left / right
- `r` / `f` : Heave up / down
- `q` / `e` : Yaw left / right
- `x` or `Space` : Stop (neutral all axes)
- `+` / `-` : Adjust thrust scale (`10%..100%`)

You can also command via standard ROS 2 CLI:
```bash
ros2 topic pub --once /catfish/mode std_msgs/msg/String "{data: 'STABILIZE'}"
ros2 topic pub --once /catfish/arm std_msgs/msg/Bool "{data: true}"
ros2 topic pub -r 10 /catfish/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {z: 0.0}}"
```

---

## ROS 2 Nodes & Topics

| Node | Role | Subscribes | Publishes / External I/O |
| :--- | :--- | :--- | :--- |
| `/stonefish_ros2/stonefish_simulator` *(or `_nogpu`)* | Rigid-body hydrodynamics, buoyancy (`15.5 kg` vs `16.0 kg` displaced), 7× T200 thrusters, simulated sensors | `/catfish/thruster_setpoints` (`Float64MultiArray`) | `/catfish/imu` (`Imu`), `/catfish/odometry` (`Odometry`), `/catfish/pressure` (`FluidPressure`), `/catfish/dvl` (`DVL`), `/catfish/dvl/range` (`Range`), `/catfish/thruster_state` (`ThrusterState`), `/tf` |
| `/ardusub_bridge_node` | JSON-SITL UDP protocol translator (no control/mixing logic) | `/catfish/imu`, `/catfish/odometry` | `/catfish/thruster_setpoints`; UDP `0.0.0.0:9002` (`servo_packet_16` in, JSON truth state replied to ArduSub source port) |
| `/teleop_relay_node` | `pymavlink` command relay (`20 Hz` `MANUAL_CONTROL`, `0.5 s` stale-command failsafe, drains MAVLink telemetry) | `/catfish/cmd_vel` (`Twist`), `/catfish/arm` (`Bool`), `/catfish/mode` (`String`) | MAVLink over `tcp:127.0.0.1:5762` (`SERIAL1`) |
| `/cli_teleop_node` | Interactive terminal keyboard controller (`10 Hz` latched republish) | — | `/catfish/cmd_vel`, `/catfish/arm`, `/catfish/mode` |

---

## Configuration & Tuning

- **Vehicle geometry, mass & buoyancy:** [`src/rov_sim/scenarios/catfish_vehicle.scn`](src/rov_sim/scenarios/catfish_vehicle.scn) (`15.5 kg` total mass vs `16.0 kg` displaced water = `+0.5 kg` / `~4.9 N` positive buoyancy; FRD frame; `inverted_setpoint="true"` on CCW thrusters `T2`, `T3`, `T6`).
- **World environment:** [`src/rov_sim/scenarios/catfish_world.scn`](src/rov_sim/scenarios/catfish_world.scn) (open water, `30 m` flat seabed, spawns at `z = 2.0 m`).
- **ArduSub SITL PIDs:** [`src/rov_sim/config/ardusub_catfish.parm`](src/rov_sim/config/ardusub_catfish.parm) (`FRAME_CONFIG=7`, softened `ATC_RAT_*` attitude rates and `PSC_D_*` depth-hold gains, `MOT_THST_HOVER=0.49`).

---

## Hardware Transferability & Running on the RPi + Pixhawk 6C

- **Directly reusable on real hardware:** ArduSub (`SUB_FRAME_CUSTOM`, `FRAME_CONFIG=7`), `teleop_relay_node`, `cli_teleop`, and any ROS 2 autonomy publishing `/catfish/cmd_vel`, `/catfish/arm`, and `/catfish/mode`.
- **Simulation-only:** Stonefish and `ardusub_bridge_node` are replaced by the physical vehicle, Pixhawk 6C, ESCs, and real sensors.
- **On the RPi (`uwu@192.168.1.10`):**
  1. Start MAVProxy splitter (`~/start_pixhawk_mavproxy.sh`, routes Pixhawk USB serial to QGC on laptop `:14550`, `teleop_relay_node` on `:14551`, and `mavros` on `:14540`):
     ```bash
     ~/start_pixhawk_mavproxy.sh
     ```
  2. Launch the hardware ROS 2 stack (add `use_mavros:=true` whenever you want `/mavros/*` topics/services):
     ```bash
     source /opt/ros/jazzy/setup.bash && source ~/catfish_ws/install/setup.bash
     ros2 launch rov_sim catfish_hw.launch.py
     ```
  3. Run `ros2 run rov_sim cli_teleop` on either the RPi or your laptop (`ROS_DOMAIN_ID=0`).
- **Must re-calibrate in-pool:** Thruster spin polarity (`MOT_1_DIRECTION`..`MOT_7_DIRECTION`, props OFF first), true mass/trim/tether drag, `ATC_RAT_*` and `PSC_D_*` PID gains, compass/accelerometer/depth sensor calibration, and keeping real `ARMING_CHECK` enabled (do **not** copy SITL `ARMING_SKIPCHK=16776767`).
