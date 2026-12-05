#!/usr/bin/env bash
# Record what the Writer's webcam sees to ~/recordings/cam_<date>.mkv, in the background.
# It keeps recording if the SSH session or Wi-Fi drops while the robot drives.
#   bash record_camera.sh [device] [size] [fps]     (defaults: /dev/video0 1280x720 30)
#   bash stop_camera.sh                              stops and closes the file cleanly
# The camera's own MJPEG stream is copied as is (no re-encoding: the Pi CPU stays free for ROS).
# Only one program can use the camera: stop victim_fire_demo.py first.
set -e
DEV=${1:-/dev/video0}
SIZE=${2:-1280x720}
FPS=${3:-30}
OUT_DIR=~/recordings
mkdir -p "$OUT_DIR"
OUT="$OUT_DIR/cam_$(date +%Y%m%d_%H%M%S).mkv"

if pgrep -f "[f]fmpeg .*-f v4l2" >/dev/null; then
  echo "already recording:"; ls -t "$OUT_DIR" | head -1; exit 0
fi
if pgrep -f "[v]ictim_fire_demo" >/dev/null; then
  echo "victim_fire_demo.py holds the camera: stop it first (pkill -f [v]ictim_fire_demo)"; exit 1
fi
command -v ffmpeg >/dev/null || { echo "ffmpeg missing: sudo apt install -y ffmpeg"; exit 1; }

nohup ffmpeg -hide_banner -loglevel warning -nostdin \
  -f v4l2 -input_format mjpeg -video_size "$SIZE" -framerate "$FPS" -i "$DEV" \
  -c copy "$OUT" > "$OUT_DIR/ffmpeg.log" 2>&1 &
sleep 3
if pgrep -f "[f]fmpeg .*-f v4l2" >/dev/null; then
  echo "recording -> $OUT"
else
  echo "ffmpeg stopped, log:"; cat "$OUT_DIR/ffmpeg.log"; exit 1
fi
