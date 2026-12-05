#!/usr/bin/env bash
# Start the phone remote: udp_teleop in the ROS container + the web page / camera on the Pi.
# The ROS stack (robot.launch.py or command_post_test.launch.py) must already be running.
#   bash start_remote.sh          recording starts at once (REC button toggles it)
#   NOREC=1 bash start_remote.sh  start without recording
#   bash start_remote.sh stop     stop everything (the recording is closed properly)
HERE=$(cd "$(dirname "$0")" && pwd)
LOG=~/recordings/remote.log
mkdir -p ~/recordings

stop_all() {
  pkill -INT -f "[w]eb_remote/remote.py" && sleep 2
  pkill -INT -f "[f]fmpeg .*-f v4l2"         # a recorder from drive_ros.sh / record_camera.sh
  sg docker -c "docker exec living_map_ros pkill -f [u]dp_teleop.py" 2>/dev/null
  true
}

if [ "$1" = "stop" ]; then stop_all; echo "remote stopped"; ls -lh ~/recordings/*.mkv 2>/dev/null | tail -3; exit 0; fi

stop_all
sg docker -c "docker exec -d living_map_ros bash -ic 'python3 /ws/scripts/udp_teleop.py > /tmp/udp_teleop.log 2>&1'"
REC_AT_START=$([ -n "$NOREC" ] && echo 0 || echo 1) nohup python3 "$HERE/remote.py" > "$LOG" 2>&1 &
sleep 3
if pgrep -f "[w]eb_remote/remote.py" >/dev/null; then
  for ip in $(hostname -I); do case $ip in *:*|172.17.*) ;; *) echo "open on the phone:  http://$ip:8080";; esac; done
else
  echo "remote did not start:"; cat "$LOG"
fi
