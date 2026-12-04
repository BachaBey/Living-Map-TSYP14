#!/usr/bin/env bash
# Report an event to beacon_link as a sensor would (demo): the Writer drops an event beacon here.
# Usage (on the Pi or in the container): fake_event.sh gas|fire|alive|dead|hold [value or seconds]
#   gas    MQ-2 gas leak (event 1)        fire   fire (event 2)
#   alive  victim alive (event 3)         dead   victim unresponsive (event 4)
#   hold   stop the robot N seconds (default 15)
set -euo pipefail
case "${1:-}" in
  gas)   msg="1 ${2:-150}" ;;
  fire)  msg="2 ${2:-200}" ;;
  alive) msg="3 ${2:-0}" ;;
  dead)  msg="4 ${2:-0}" ;;
  hold)  msg="hold ${2:-15}" ;;
  *) echo "usage: $0 gas|fire|alive|dead|hold [value]"; exit 1 ;;
esac
echo -n "$msg" > /dev/udp/127.0.0.1/5005
echo "sent: $msg"
