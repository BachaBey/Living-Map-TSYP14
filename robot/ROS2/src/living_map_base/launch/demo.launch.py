"""Demo in a small test area, one command: the whole Writer autonomy + the live Command Post.

Robot bring-up (base, EKF, LiDAR, SLAM, map tiles, beacon_link with config/beacon_link_demo.yaml),
Nav2 + frontier explorer, and the TEST MQTT bridge with fast map tiles, so the Command Post at
http://<laptop>:5173/?broker=ws://tsyp.local:9001 shows the map, the Writer and every beacon drop.

Run in the container:  /ws/scripts/restart.sh demo.launch.py
Camera (on the Pi, outside the container):
    python victim_fire_demo.py --usb --no-window --mjpeg --events
Fake gas leak:  bash ~/living_map/ROS2/scripts/fake_event.sh gas
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('living_map_base'), 'launch')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'writer_explore.launch.py')),
            launch_arguments={'dashboard': 'true', 'beacon_config': 'beacon_link_demo.yaml'}.items()),
    ])
