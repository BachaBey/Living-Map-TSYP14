#!/usr/bin/env bash
# Install the /dev/lidar and /dev/esp32 names on the Pi (run there with sudo).
set -euo pipefail
cp "$(dirname "$0")/99-living-map.rules" /etc/udev/rules.d/
udevadm control --reload-rules
udevadm trigger --action=add --subsystem-match=tty
ls -l /dev/lidar /dev/esp32
