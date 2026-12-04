#!/usr/bin/env bash
# Print the publish rate of each topic given (default: the robot's main topics).
source /ws/scripts/ros_env.sh
topics=("$@")
[ ${#topics[@]} -eq 0 ] && topics=(/odom /imu /odometry/filtered /scan /map)
for t in "${topics[@]}"; do
  rate=$(timeout 5 ros2 topic hz "$t" 2>/dev/null | grep 'average rate' | tail -1)
  echo "$t: ${rate:-no messages}"
done
