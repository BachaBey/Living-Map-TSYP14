#!/usr/bin/env bash
# On the laptop (Git Bash): copy the robot's webcam recordings and convert them to MP4 (H.264).
#   bash fetch_recordings.sh <pi-ip> [dest]      e.g. bash fetch_recordings.sh 192.168.53.242
set -e
IP=${1:?Pi IP address}
DEST=${2:-./recordings}
mkdir -p "$DEST"
scp -o HostKeyAlias=tsyp.local "tsyp@$IP:recordings/*.mkv" "$DEST/"
if command -v ffmpeg >/dev/null; then
  for f in "$DEST"/*.mkv; do
    [ -f "${f%.mkv}.mp4" ] || ffmpeg -v error -i "$f" -c:v libx264 -crf 20 -preset fast -pix_fmt yuv420p "${f%.mkv}.mp4"
  done
fi
ls -lh "$DEST"
