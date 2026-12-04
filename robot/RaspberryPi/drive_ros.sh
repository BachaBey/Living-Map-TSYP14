#!/usr/bin/env bash
# Drive the robot by keyboard through ROS (/cmd_vel) while the ROS stack runs in the container.
# Use this instead of serial_drive.py whenever robot.launch.py / command_post_test.launch.py is running
# (base_bridge then owns the ESP32 port). AZERTY keys: z forward, s back, q left, d right, space stop,
# + / - speed, x quit.
exec docker exec -it living_map_ros bash -ic "python3 /ws/scripts/teleop_azerty.py"
