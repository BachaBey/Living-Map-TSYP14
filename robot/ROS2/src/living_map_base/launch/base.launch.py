from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='living_map_base',
            executable='base_bridge',
            name='base_bridge',
            output='screen',
            parameters=[{
                'port': '/dev/esp32',
                'track_width': 0.20,         # m, CALIBRATE (rotate 360 deg in place)
                'counts_per_meter_left': 890.0,   # same values as COUNTS_PER_METER_LEFT/RIGHT
                'counts_per_meter_right': 831.0,  # in the firmware (1 m hand push)
                'max_speed': 0.4,            # m/s, report section 7.1
            }],
        ),
    ])
