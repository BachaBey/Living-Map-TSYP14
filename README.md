# Living Map — Spatial Memory for Emergency Robots

**Team Sanafer** (South Mediterranean University) · TSYP14 IEEE RAS × IEEE AESS Technical Challenge

A Writer / Executor robot system with beacon-relay spatial memory for GPS-denied search and rescue
(environment: Urban Search & Rescue, ground floor of a damaged building).

- The **Writer** robot explores the building on its own (LiDAR SLAM + frontier exploration), detects
  victims (alive / unresponsive), fire and gas, and drops small **ESP-NOW beacons**: at every event, and
  wherever the radio link to the last beacon gets weak. Each beacon stores the path from the previous
  one as FORWARD / TURN primitives, so the beacon chain is both a **radio relay** to the entrance and
  a **recorded trail**.
- The **PEB** (Paired Entry Beacons) sits at the entrance: PEB-Inside is the origin (0, 0) of the map,
  stores every event frame and briefs the robots; PEB-Outside has GPS and 4G and talks to the
  Command Post through an MQTT broker. The two halves are joined by a cable.
- The **Command Post** shows the live 3D map, the events on a GPS map, and dispatches an
  **Executor** to each event after the operator's OK.
- The **Executors** (identical robots) are briefed at the PEB, follow the beacon trail to the event,
  check it with their own sensors and act: first-aid kit, marker kit, or a fire-extinguisher ball.

Robots never talk to the Command Post directly: everything goes through the PEB pair (the Outside
Network Area).

<p align="center">
  <img src="docs/images/writer_side.jpg" width="49%" alt="The Writer robot, side view">
  <img src="docs/images/writer_front.jpg" width="49%" alt="The Writer robot, front view with the USB webcam">
</p>
<p align="center"><em>The final Writer: tracked chassis, YDLIDAR G4, USB webcam and the beacon rack (yellow).
More photos: <a href="docs/images/writer_top.jpg">top</a>, <a href="docs/images/writer_angle.jpg">angled</a>,
<a href="docs/images/writer_front_tall.jpg">front</a>.</em></p>

```
 INSIDE (no GPS, no network)                                    OUTSIDE NETWORK AREA
 Writer ──ESP-NOW── beacon ── beacon ── … ── PEB-Inside ══cable══ PEB-Outside ──4G·MQTT── Command Post
 Executor ─ follows the trail ──────────────┘   (origin 0,0)        (GPS)                   (web app)
```

## Documents

| | |
|---|---|
| **Final technical report** (every part and technology explained) | [Final report (PDF)](docs/final_report/Final%20Report%20-%20TSYP%20RAS%20x%20AESS%20-%20Team%20Sanafer.pdf) · [Markdown](docs/final_report/FINAL_REPORT.md) |
| User manual (1 page) | [docs/user_manual/Living_Map_User_Manual.pdf](docs/user_manual/Living_Map_User_Manual.pdf) |
| Pitch slides | [docs/presentation/Living_Map_Pitch.pdf](docs/presentation/Living_Map_Pitch.pdf) |
| **Real robot demo** (1 min, 2.5× speed) | [docs/demo/writer_fablab_demo.mp4](docs/demo/writer_fablab_demo.mp4): the Writer in our FabLab, victim detection, its 4 beacon drops, the Command Post |
| Animated mission | [40 s mission](docs/demo/demo_mission_40s.mp4) · [60 s version](docs/demo/demo_mission.mp4) · mission viewers (Windows): [40 s mission](simulation/mission_viewer/LivingMap_40s.exe), [60 s mission](simulation/mission_viewer/LivingMap.exe) |
| Phase 1 report (October 2026, design stage; the final report describes the system as built) | [docs/report/Living_Map_Phase1_Report.pdf](docs/report/Living_Map_Phase1_Report.pdf) · LaTeX sources in [docs/report/](docs/report/) |
| Radio frame format (single source of truth) | [docs/protocol/frame-format.md](docs/protocol/frame-format.md) |
| Command Post ⇄ PEB-Outside (MQTT) | [command_post/MQTT_PROTOCOL.md](command_post/MQTT_PROTOCOL.md) |

## Repository layout

```
├── robot/                      Writer and Executor robots
│   ├── Firmware/               ESP32: track speed PID, encoders, IMU, beacon rack, ESP-NOW radio (PlatformIO, robot/platformio.ini)
│   ├── RaspberryPi/            robot tools, webcam recording, udev rules, Wi-Fi setup
│   ├── ROS2/                   ROS 2 Jazzy in Docker: living_map_base package (bridge, EKF, SLAM, Nav2, explorer, map tiles, beacon link)
│   └── deploy.sh               push the Pi code to the robot over SSH
├── firmware/                   beacon network
│   ├── beacon/                 droppable beacon (ESP32 / ESP8266): stores one frame, rebroadcasts it, relays the mesh
│   ├── peb/                    PEB-Inside and PEB-Outside (cable, 2G/4G or Wi-Fi uplink, MQTT)
│   └── shared/                 living_map_protocol: lm_frame.h, used by the beacons, the PEB and the robots
├── command_post/               React + Vite web app: live 3D map, GPS map, event popups, dispatch
├── computer_vision/            victim (YOLOv8-pose + liveness) and fire detection
├── simulation/                 Gazebo factory scenario, mission viewer
├── tools/                      ESP-NOW mesh monitor (Rust TUI), frame builder, mesh simulator
├── mechanical/                 3D parts: as built on the robot, design sources, phase 1 design
├── experiments/                ESP8266 mesh testbed, first stepper test
└── docs/                       protocol, report, decisions, hardware registry, manual, slides, videos
```

## How the robot talks to the beacons

The robot ESP32 (`robot/Firmware/base_controller`) is the robot's radio on the beacon mesh. It uses
the same frame format as the beacons and the PEB (`firmware/shared/living_map_protocol/src/lm_frame.h`):

| Robot ESP32 | Frame / packet | Beacons and PEB |
|---|---|---|
| Writer, before a drop: `L` line from the Pi | **LOAD** (beacon MAC + EVENT_BEACON frame), repeated until **LOAD_ACK** | the empty beacon stores the frame, then rebroadcasts it every 3 s |
| Writer, live map: `T` / `P` lines | **MAP_TILE** `0x05`, **POSE** `0x06` | relayed hop by hop to PEB-Inside, up the cable, to the Command Post |
| every 10 s, and at once on an order | **STATUS_UPDATE** heartbeat `0x02` | PEB-Inside briefs the robot the first time it hears it |
| receives | **GO_TRIGGER** `0x02` for its id → `O` line to the Pi | sent by the Command Post through PEB-Outside |
| receives | **EVENT_BEACON** `0x01` + signal strength → `F` / `Q` lines | the beacons' rebroadcasts and the PEB-Inside brief |
| Executor, event handled: `D` line | **STATUS_UPDATE** mission done `0x03` | the Command Post marks the event done |

On the Raspberry Pi, `beacon_link` (`robot/ROS2/src/living_map_base/living_map_base/beacon_link.py`)
decides when the Writer drops a beacon (event, or smoothed RSSI of the last beacon below −80 dBm),
turns the path since the last beacon into FORWARD / TURN primitives, loads the beacon and only then
pushes it out of the magazine. On both robots it rebuilds the beacon trail with every beacon's
position for navigation (`/beacon_trail`).

Robot ids: Writers `0x01`–`0x7F`, Executors `0x80`–`0xFE` (`robot/platformio.ini`: env `writer`,
env `executor`). Every device uses Wi-Fi channel 1.

## Getting started

**Robot ESP32** (PlatformIO): `cd robot && pio run -e writer` (or `-e executor`). On the robot the
ESP32 is flashed through the Raspberry Pi: `Firmware/tools/flash_via_pi.sh writer`.

**Raspberry Pi** (Raspberry Pi OS 64-bit, ROS 2 Jazzy in Docker, see `robot/ROS2/docker`):
`./deploy.sh` from `robot/`, then inside the container
`/ws/scripts/restart.sh writer_explore.launch.py`. List the magazine's beacon MACs in drop order in
`robot/ROS2/src/living_map_base/config/beacon_link.yaml`.

**Beacons**: `cd firmware/beacon && pio run -e esp32 -t upload` (or `-e esp8266`). Each beacon prints
its MAC at boot; switch it on before loading it in the magazine. See [firmware/beacon/README.md](firmware/beacon/README.md).

**PEB**: `cd firmware/peb && pio run -e inside -t upload`, then `-e outside` (2G/4G modem) or
`-e outside_wifi` (phone hotspot). Set the broker and the APN in `platformio.ini`. See
[firmware/peb/README.md](firmware/peb/README.md).

**Command Post**: `cd command_post && npm install && npm run dev`, open `http://localhost:5173`.
Under **Connection** enter the broker's WebSocket URL, the prefix `livingmap/e1` and ψ. Add
`?demo` to the URL to replay a mission without robots.

**Computer vision**: `python computer_vision/victim_fire_demo.py` (full pipeline), `fire_cam.py` (fire
only). See [computer_vision/README.md](computer_vision/README.md).

## Hardware

Tracked 3D-printed chassis, 2 × 25GA-370 12 V gear motors with Hall encoders on 2 × BTS7960
drivers, 3S Li-ion pack, Raspberry Pi 4 + ESP32, YDLIDAR G4, MPU-6050 IMU, GY-271 magnetometer,
USB webcam (720p, front), MQ-2 gas sensor. Writer: beacon magazine with a 28BYJ-48 rack. Executor: kit drum (6 kits)
and ball lane (2 extinguisher balls). Beacons: ESP32 or ESP8266 on one 18650 cell. Pin-outs are in the
header comments of `robot/Firmware/base_controller/base_controller.ino`; board registry in
[docs/hardware/boards.md](docs/hardware/boards.md).

## Licences

Third-party parts keep their own licences: see `simulation/factory_environment_simulation/licenses/`
and `tools/roidome_tui/LICENSE`.

## Team

Team Sanafer, South Mediterranean University. Contributors (GitHub): [BachaBey](https://github.com/BachaBey)
(robots: navigation, firmware, ROS 2, Command Post), [3ab3abb](https://github.com/3ab3abb) (beacon
network and PEB firmware, frame format, tools, simulation, report),
[Ahmed-Hammoda](https://github.com/Ahmed-Hammoda). Merged from
[BachaBey/RASxAESS](https://github.com/BachaBey/RASxAESS) and
[3ab3abb/TSYP-14-RASxAESS](https://github.com/3ab3abb/TSYP-14-RASxAESS).
