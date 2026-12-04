"""Full robot bring-up for mapping: ESP32 base, LiDAR, EKF (encoders + gyro), slam_toolbox, and
the map tiler that sends the live map to the beacon network."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('living_map_base')
    slam_share = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        # 5 tiles/s fits the ESP-NOW beacon budget; the test bridge to the Command Post uses more
        DeclareLaunchArgument('tiles_per_second', default_value='5.0'),
        # Unchanged tiles are resent slowly so a lost tile (or a late Command Post) catches up
        DeclareLaunchArgument('refresh_tiles_per_second', default_value='0.5'),
        DeclareLaunchArgument('role', default_value='writer', description='writer or executor'),
        DeclareLaunchArgument('beacon_config', default_value='beacon_link.yaml',
                              description='beacon_link parameters in config/ (beacon_link_demo.yaml: small test area)'),
        Node(
            package='living_map_base',
            executable='base_bridge',
            name='base_bridge',
            output='screen',
            parameters=[{
                'port': '/dev/esp32',
                'track_width': 0.20,              # m, CALIBRATE
                'counts_per_meter_left': 890.0,
                'counts_per_meter_right': 831.0,
                'max_speed': 0.4,
                'publish_tf': False,              # the EKF publishes odom -> base_link
            }],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(share, 'config', 'ekf.yaml')],
        ),
        # Live map for the Command Post: SLAM map -> tiles -> ESP32 -> beacons -> PEB -> Command Post
        Node(
            package='living_map_base',
            executable='map_tiler',
            name='map_tiler',
            output='screen',
            parameters=[{'tiles_per_second': ParameterValue(LaunchConfiguration('tiles_per_second'),
                                                            value_type=float),
                         'refresh_tiles_per_second': ParameterValue(
                             LaunchConfiguration('refresh_tiles_per_second'), value_type=float)}],
        ),
        # Robot side of the beacon network: beacon drops (Writer), orders, beacon trail
        Node(
            package='living_map_base',
            executable='beacon_link',
            name='beacon_link',
            output='screen',
            parameters=[PathJoinSubstitution([share, 'config', LaunchConfiguration('beacon_config')]),
                        {'role': LaunchConfiguration('role')}],
        ),
        # The GY-521 is mounted flat with its axes along the robot's: identity transform
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu',
            arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'lidar.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': os.path.join(share, 'config', 'slam_toolbox.yaml'),
                              'use_sim_time': 'false'}.items()),
    ])
