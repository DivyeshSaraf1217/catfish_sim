"""Bring up the full Catfish v1.2 teleoperated ArduSub simulation.

Starts, in order:
  1. Stonefish physics (with 3D GUI window by default -- use gui:=false
     for headless mode), loading catfish_world.scn.
  2. ardusub_bridge_node -- the ArduSub JSON-SITL <-> Stonefish protocol
     bridge (ground-truth state out, thruster PWM in). ArduSub itself
     (sim_vehicle.py -v ArduSub -f vectored --model JSON) is run separately
     by the user, NOT launched here, since it is not a ROS 2 node.
  3. teleop_relay_node -- the ROS 2-facing high-level teleop interface
     (Twist on /catfish/cmd_vel -> MAVLink MANUAL_CONTROL to ArduSub).

Typical usage:
    # terminal 1 (-L RATBeach sets sea-level alt=0 so SITL baro depth works)
    sim_vehicle.py -v ArduSub -f vectored --model JSON -L RATBeach \
      --add-param-file=~/nemo_sim/src/rov_sim/config/ardusub_catfish.parm --map --console

    # terminal 2
    ros2 launch rov_sim catfish_sim.launch.py

    # terminal 3 (CLI control)
    ros2 run rov_sim cli_teleop
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    rov_sim_share = get_package_share_directory('rov_sim')
    stonefish_ros2_share = get_package_share_directory('stonefish_ros2')

    gui = LaunchConfiguration('gui')
    simulation_rate = LaunchConfiguration('simulation_rate')
    window_res_x = LaunchConfiguration('window_res_x')
    window_res_y = LaunchConfiguration('window_res_y')
    scenario_desc = LaunchConfiguration('scenario_desc')
    ardusub_sensor_port = LaunchConfiguration('ardusub_sensor_port')
    bridge_listen_port = LaunchConfiguration('bridge_listen_port')
    mavlink_connection = LaunchConfiguration('mavlink_connection')

    gui_arg = DeclareLaunchArgument('gui', default_value='true')
    simulation_rate_arg = DeclareLaunchArgument('simulation_rate', default_value='100.0')
    window_res_x_arg = DeclareLaunchArgument('window_res_x', default_value='1920')
    window_res_y_arg = DeclareLaunchArgument('window_res_y', default_value='1120')
    scenario_desc_arg = DeclareLaunchArgument(
        'scenario_desc',
        default_value=os.path.join(rov_sim_share, 'scenarios', 'catfish_world.scn'))
    ardusub_sensor_port_arg = DeclareLaunchArgument('ardusub_sensor_port', default_value='9003')
    bridge_listen_port_arg = DeclareLaunchArgument('bridge_listen_port', default_value='9002')
    mavlink_connection_arg = DeclareLaunchArgument(
        'mavlink_connection', default_value='tcp:127.0.0.1:5762')

    stonefish_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(stonefish_ros2_share, 'launch', 'stonefish_simulator.launch.py')),
        launch_arguments={
            'simulation_data': '/usr/local/share/Stonefish',
            'scenario_desc': scenario_desc,
            'simulation_rate': simulation_rate,
            'window_res_x': window_res_x,
            'window_res_y': window_res_y,
        }.items(),
        condition=IfCondition(gui),
    )

    stonefish_nogpu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(stonefish_ros2_share, 'launch', 'stonefish_simulator_nogpu.launch.py')),
        launch_arguments={
            'simulation_data': '/usr/local/share/Stonefish',
            'scenario_desc': scenario_desc,
            'simulation_rate': simulation_rate,
        }.items(),
        condition=UnlessCondition(gui),
    )

    bridge_node = Node(
        package='rov_sim',
        executable='ardusub_bridge_node',
        name='ardusub_bridge_node',
        output='screen',
        parameters=[{
            'ardusub_sensor_port': ardusub_sensor_port,
            'bridge_listen_port': bridge_listen_port,
        }],
    )

    # teleop_relay_node's installed entry point runs under the system
    # python3 (fixed shebang), which does not have pymavlink installed --
    # it only lives in the venv-ardupilot virtualenv used for SITL. Rather
    # than touching the system-managed python environment, point this one
    # node's PYTHONPATH at that venv's site-packages (same Python 3.12 ABI)
    # so the existing pymavlink install becomes importable without a
    # second copy and without any system-wide pip changes.
    _pymavlink_site_packages = os.path.expanduser(
        '~/venv-ardupilot/lib/python3.12/site-packages')
    _teleop_additional_env = {}
    if os.path.isdir(_pymavlink_site_packages):
        # APPEND to the PYTHONPATH the workspace's own install/setup.bash
        # already set (that's what lets this node find its OWN rov_sim
        # package metadata) -- replacing it outright breaks entry-point
        # discovery (importlib.metadata.PackageNotFoundError: rov-sim).
        _existing_pythonpath = os.environ.get('PYTHONPATH', '')
        _teleop_additional_env['PYTHONPATH'] = (
            _pymavlink_site_packages + os.pathsep + _existing_pythonpath
            if _existing_pythonpath else _pymavlink_site_packages)

    teleop_node = Node(
        package='rov_sim',
        executable='teleop_relay_node',
        name='teleop_relay_node',
        output='screen',
        parameters=[{
            'mavlink_connection': mavlink_connection,
        }],
        additional_env=_teleop_additional_env,
    )

    return LaunchDescription([
        gui_arg,
        simulation_rate_arg,
        window_res_x_arg,
        window_res_y_arg,
        scenario_desc_arg,
        ardusub_sensor_port_arg,
        bridge_listen_port_arg,
        mavlink_connection_arg,
        stonefish_gui,
        stonefish_nogpu,
        bridge_node,
        teleop_node,
    ])
