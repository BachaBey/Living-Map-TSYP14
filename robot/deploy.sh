#!/usr/bin/env bash
# Push the Raspberry Pi code to the robot over SSH (Git Bash on Windows, or Linux/macOS).
# Needs the "robot" host in ~/.ssh/config. Usage: ./deploy.sh
# On the Pi the code lands in ~/living_map/, next to the Python venv ~/living_map/.venv.
set -euo pipefail

HOST="${1:-robot}"
cd "$(dirname "$0")"

# tar over ssh: works without rsync, which Git Bash does not ship
tar --exclude='__pycache__' --exclude='*.pyc' -cf - RaspberryPi ROS2 \
  | ssh "$HOST" 'mkdir -p ~/living_map && tar -xf - -C ~/living_map'
# camera script (runs on the Pi, outside the container): ~/living_map/computer_vision
tar --exclude='__pycache__' --exclude='yolov8s-pose.pt' --exclude='*.csv' -C .. -cf - computer_vision \
  | ssh "$HOST" 'tar -xf - -C ~/living_map'

echo "Deployed to $HOST:~/living_map"
