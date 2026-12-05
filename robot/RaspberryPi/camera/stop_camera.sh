#!/usr/bin/env bash
# Stop the webcam recording started by record_camera.sh (SIGINT lets ffmpeg close the file).
pkill -INT -f "[f]fmpeg .*-f v4l2" && sleep 2 || echo "not recording"
ls -lh ~/recordings/*.mkv 2>/dev/null | tail -3
