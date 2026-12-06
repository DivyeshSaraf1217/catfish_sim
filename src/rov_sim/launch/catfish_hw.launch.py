"""Bring up Catfish v1.2 ROS 2 nodes for real Pixhawk hardware (on companion RPi).

Starts:
  1. teleop_relay_node -- relays /catfish/cmd_vel, /catfish/arm, /catfish/mode
     to the Pixhawk over MAVLink (default: udpout:127.0.0.1:14551 via MAVProxy).
  2. Optional MAVROS (use_mavros:=true) -- connects to MAVProxy's MAVROS port
     (default fcu_url:=udp://:14540@) or directly to serial.

Typical usage on RPi (with ~/start_pixhawk_mavproxy.sh running):
    ros2 launch rov_sim catfish_hw.launch.py
    # or with MAVROS enabled too:
    ros2 launch rov_sim catfish_hw.launch.py use_mavros:=true
"""
import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mavlink_connection = LaunchConfiguration('mavlink_connection')
    use_mavros = LaunchConfiguration('use_mavros')
    fcu_url = LaunchConfiguration('fcu_url')
    gcs_url = LaunchConfiguration('gcs_url')

    mavlink_connection_arg = DeclareLaunchArgument(
        'mavlink_connection', default_value='udpout:127.0.0.1:14551')
    use_mavros_arg = DeclareLaunchArgument('use_mavros', default_value='false')
    fcu_url_arg = DeclareLaunchArgument('fcu_url', default_value='udp://:14540@')
    gcs_url_arg = DeclareLaunchArgument('gcs_url', default_value='')

    _site_pkgs = sorted(glob.glob(
        os.path.expanduser('~/venv-ardupilot/lib/python*/site-packages')))
    _teleop_additional_env = {}
    if _site_pkgs:
        _existing_pythonpath = os.environ.get('PYTHONPATH', '')
        _joined = os.pathsep.join(_site_pkgs)
        _teleop_additional_env['PYTHONPATH'] = (
            _joined + os.pathsep + _existing_pythonpath
            if _existing_pythonpath else _joined)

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

    actions = [
        mavlink_connection_arg,
        use_mavros_arg,
        fcu_url_arg,
        gcs_url_arg,
        teleop_node,
    ]

    try:
        mavros_share = get_package_share_directory('mavros')
        mavros_launch = IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(mavros_share, 'launch', 'apm.launch')),
            launch_arguments={
                'fcu_url': fcu_url,
                'gcs_url': gcs_url,
            }.items(),
            condition=IfCondition(use_mavros),
        )
        actions.append(mavros_launch)
    except Exception:
        # mavros is optional; teleop_relay_node still works without it.
        pass

    return LaunchDescription(actions)
