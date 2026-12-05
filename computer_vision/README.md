# Computer vision

Camera images in, `(event_type, event_value)` out. The Writer puts that pair in the EVENT_BEACON it
drops (see [`docs/protocol/frame-format.md`](../docs/protocol/frame-format.md)).

| Script | What it does |
|---|---|
| `victim_fire_demo.py` | Full pipeline: YOLOv8-pose victims + liveness (movement, then breathing on the torso), fire (colour + flicker heuristic, or a fire model if present). `--events` sends confirmed events to the robot (UDP 5005 → `beacon_link`, which drops an event beacon). `--mjpeg` streams the annotated view on port 8090. Setup for the Raspberry Pi (PyTorch, NCNN export) in the script header. |
| `fire_cam.py` | Fire detection only (same heuristic as above, no neural network: OpenCV + numpy), live view on port 8090, records the annotated view to `~/recordings/fire_<date>.avi`. Raspberry Pi with the USB webcam. |
