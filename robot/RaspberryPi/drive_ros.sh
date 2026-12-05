#!/usr/bin/env bash
# Drive the robot by keyboard through ROS (/cmd_vel) while the ROS stack runs in the container.
# Use this instead of serial_drive.py whenever robot.launch.py / command_post_test.launch.py is running
# (base_bridge then owns the ESP32 port). AZERTY keys: z forward, s back, q left, d right, space stop,
# + / - speed, x quit.
# The webcam records while you drive (~/recordings/cam_<date>.mkv): it starts with this script and
# stops when you quit with x. If the SSH link drops, the recording keeps going (stop_camera.sh).
# NOREC=1 bash drive_ros.sh   drives without recording.
CAM=~/living_map/RaspberryPi/camera
if [ -z "$NOREC" ]; then
  bash "$CAM/record_camera.sh" || echo "(no recording, driving anyway)"
  sleep 1
fi
docker exec -it living_map_ros bash -ic "python3 /ws/scripts/teleop_azerty.py"
if [ -z "$NOREC" ]; then
  bash "$CAM/stop_camera.sh"
fi
