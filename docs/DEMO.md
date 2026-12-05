# Demo runbook: recording the Writer in a small test area

What the recording shows:
- the Writer explores the area on its own and drops a beacon every 1.5 m;
- its camera finds a victim (it stops 15 s to check breathing) and a fire, and a gas leak is
  reported, each one dropping an event beacon on the spot;
- the Command Post builds the map live and shows every beacon, the robot, and what the camera sees.

## 0. Before (once)

1. Charge the 3S pack to 12.6 V (4.2 V per cell). Turning fails below about 11 V.
2. Load the beacon magazine and set the rack at its start.
3. From the PC (Git Bash, in `robot/`):
   ```
   ./deploy.sh                                   # Pi code + camera script
   Firmware/tools/flash_via_pi.sh writer         # robot ESP32 (stop ROS first)
   ssh robot "sg docker -c 'docker exec living_map_ros bash -ic \"cd /ws && colcon build --symlink-install\"'"
   ```
4. Plug the USB webcam into the Pi (keep the ESP32 and LiDAR cables in their own ports).

## 1. The test area

- Closed area of about 3 × 4 m, walls of cardboard or furniture at least 20 cm high (the LiDAR
  must see them), no glass or mirrors.
- **Victim**: a person lying still on the floor (or sitting, moving: "alive").
- **Fire**: a phone or tablet playing a flame video, or an orange light, at camera height.
- **Gas**: a spot marked on the floor; when the robot reaches it, trigger the fake gas event.
- Writer at the entrance (the PEB position), facing inside. Do not move it for 5 s after start.

## 2. Start (three terminals on the PC)

**A, robot stack** (map, autonomy, beacons, test bridge to the Command Post):
```
ssh robot "sg docker -c 'docker exec living_map_ros /ws/scripts/restart.sh demo.launch.py'"
```

**B, camera** (detection + stream + events to the robot):
```
ssh robot
cd ~/living_map/computer_vision && source <venv with ultralytics>/bin/activate   # see the script header for the one-time setup
python victim_fire_demo.py --usb --no-window --mjpeg --events
```

**C, Command Post** (on the PC, same network as the Pi):
```
cd command_post && npm run dev
```
Open `http://localhost:5173/?broker=ws://tsyp.local:9001&camera=http://tsyp.local:8090/stream`.
The map, the Writer, every beacon (B1, B2…) and the camera stream appear in the 3D view.

**Fake gas leak** when the robot is at the gas spot:
```
ssh robot "bash ~/living_map/ROS2/scripts/fake_event.sh gas"
```
Same script for tests: `fire`, `alive`, `dead`, `hold 15`.

## 3. Recording

- ShareX (or OBS) on the PC: record the browser window (Command Post + camera panel) as MP4.
  ShareX: Capture → Screen recording, select the browser window; Shift + Print Screen starts and stops.
- A phone films the robot in the area. Start both together; clap once to sync them.
- One unbroken take of the key moment: robot finds the victim, stops, beacon drops, the beacon
  appears on the map.

## If something goes wrong

| Problem | Fix |
|---|---|
| No map on the Command Post | Broker URL `ws://tsyp.local:9001`, prefix `livingmap/e1`; on EVENT_SMU use the Pi's IP |
| Robot doesn't move | Nav2 starts 8 s and the explorer 15 s after launch; check the battery |
| Robot turns badly / stalls | Battery low; tune turn pulses with `K` (see CLAUDE.md / firmware) |
| No beacon drops | `ros2 topic echo /esp32_tx` must show `L …` then `B`; magazine size in `config/beacon_link_demo.yaml` |
| Camera does not open | `ls /dev/video*`; try `python victim_fire_demo.py 1 --usb …` for another index |
| Pi too slow (SLAM + Nav2 + camera) | Close the stream window, or raise `DETECT_MIN_INTERVAL_S` in the camera script |
| Same victim marked twice | Raise `event_min_distance` in `beacon_link_demo.yaml` |
