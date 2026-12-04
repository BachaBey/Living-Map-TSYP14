"""YDLIDAR G4 on /dev/lidar, publishing sensor_msgs/LaserScan on /scan in the laser_frame."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            parameters=[{
                'port': '/dev/lidar',
                'frame_id': 'laser_frame',
                'baudrate': 230400,
                'lidar_type': 1,           # triangulation
                'device_type': 0,          # serial
                'sample_rate': 9,          # kHz, G4
                'frequency': 7.0,          # scans per second; the G4 is unstable at 10 Hz on Pi USB power
                'abnormal_check_count': 4,
                'fixed_resolution': True,
                'reversion': True,
                'inverted': True,
                'auto_reconnect': True,
                'isSingleChannel': False,
                'intensity': False,
                'support_motor_dtr': False,
                'angle_min': -180.0,
                'angle_max': 180.0,
                'range_min': 0.12,         # G4 minimum range
                'range_max': 16.0,
                'invalid_range_is_inf': False,
            }],
        ),
        # Where the LiDAR sits on the robot: x forward, y left, z up from base_link (m).
        # MEASURE on the robot and update; yaw = pi if the LiDAR cable points forward.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.15',
                       '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                       '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
        ),
    ])
