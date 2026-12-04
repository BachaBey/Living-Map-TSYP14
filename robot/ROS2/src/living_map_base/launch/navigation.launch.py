"""Nav2 for the Writer: planner, controller, recovery behaviours and the behaviour-tree navigator."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# node name -> package that provides it
NAV2_NODES = {
    'controller_server': 'nav2_controller',
    'planner_server': 'nav2_planner',
    'behavior_server': 'nav2_behaviors',
    'bt_navigator': 'nav2_bt_navigator',
}


def generate_launch_description():
    params = os.path.join(get_package_share_directory('living_map_base'), 'config', 'nav2.yaml')
    nodes = [Node(package=package, executable=name, name=name, output='screen', parameters=[params])
             for name, package in NAV2_NODES.items()]
    nodes.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{'autostart': True, 'node_names': list(NAV2_NODES), 'bond_timeout': 10.0}],
    ))
    return LaunchDescription(nodes)
