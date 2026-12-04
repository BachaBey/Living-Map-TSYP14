"""Writer autonomous exploration: robot bring-up (base, LiDAR, EKF, SLAM) + Nav2 + frontier explorer.

dashboard:=true also runs the TEST MQTT bridge (map straight to the Command Post, bypassing the
beacons and the PEB) with faster map tiles, as command_post_test.launch.py does.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('living_map_base'), 'launch')
    dashboard = LaunchConfiguration('dashboard')
    fast = PythonExpression(["'", dashboard, "' == 'true'"])
    return LaunchDescription([
        DeclareLaunchArgument('dashboard', default_value='false',
                              description='also send the map to the Command Post through the test MQTT bridge'),
        DeclareLaunchArgument('beacon_config', default_value='beacon_link.yaml'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot.launch.py')),
            launch_arguments={
                'tiles_per_second': PythonExpression(["'20.0' if ", fast, " else '5.0'"]),
                'refresh_tiles_per_second': PythonExpression(["'10.0' if ", fast, " else '0.5'"]),
                'beacon_config': LaunchConfiguration('beacon_config'),
            }.items()),
        Node(package='living_map_base', executable='mqtt_test_bridge', name='mqtt_test_bridge',
             output='screen', condition=IfCondition(dashboard)),
        # Nav2 and the explorer wait for SLAM to publish a first map and the map -> base_link transform
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py'))),
        ]),
        TimerAction(period=15.0, actions=[
            Node(package='living_map_base', executable='frontier_explorer', name='frontier_explorer',
                 output='screen'),
        ]),
    ])
