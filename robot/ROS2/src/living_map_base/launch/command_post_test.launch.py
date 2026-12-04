"""TEST ONLY: robot bring-up + live map to the Command Post through the test MQTT broker on the Pi.

Bypasses the beacons and the PEB (not allowed in the final system); the Command Post connects to
ws://tsyp.local:9001 with the topic prefix livingmap/peb1. Map tiles are sent faster than the
beacon budget so the website fills in quickly.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('living_map_base'), 'launch')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot.launch.py')),
                                 launch_arguments={'tiles_per_second': '20.0',
                                                   'refresh_tiles_per_second': '10.0'}.items()),
        Node(package='living_map_base', executable='mqtt_test_bridge', name='mqtt_test_bridge', output='screen'),
    ])
