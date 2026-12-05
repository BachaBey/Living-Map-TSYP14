#!/usr/bin/env bash
# Stop running robot nodes and start a launch file in the background, logging to /tmp/<name>.log.
# Usage inside the container: /ws/scripts/restart.sh lidar.launch.py [name:=value ...]
#          /ws/scripts/restart.sh stop      only stops everything
set +u  # ROS setup scripts read unset variables
source /ws/scripts/ros_env.sh
patterns="ydlidar_ros2_driver_node static_transform_publisher base_bridge async_slam_toolbox_node
  ekf_node map_tiler beacon_link mqtt_test_bridge frontier_explorer controller_server planner_server
  behavior_server bt_navigator lifecycle_manager velocity_smoother watch_motion"
# kill by pattern, never this script (its own arguments may match, e.g. beacon_config:=beacon_link_demo.yaml)
stop_matching() {
  for pid in $(pgrep -f "$2"); do
    [ "$pid" = "$$" ] || kill "$1" "$pid" 2>/dev/null || true
  done
}
stop_matching -TERM "launch living_map_base"
for pattern in $patterns; do stop_matching -TERM "$pattern"; done
sleep 2
# Some nodes ignore SIGTERM (two old lifecycle_managers at 100 % CPU kept resetting Nav2): force them
for pattern in $patterns; do stop_matching -KILL "$pattern"; done
sleep 1
if [ "$1" = "stop" ]; then
  echo "robot nodes stopped"
  exit 0
fi
name="${1%%.*}"
nohup ros2 launch living_map_base "$1" "${@:2}" > "/tmp/$name.log" 2>&1 &
echo "started $1, log /tmp/$name.log"
