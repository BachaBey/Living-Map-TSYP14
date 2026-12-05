# Living Map: A Writer/Executor Robot System with Beacon-Relay Spatial Memory for GPS-Denied Search and Rescue

<p class="subtitle">Final Technical Report</p>

<p class="authors">Team Sanafer, South Mediterranean University, Tunis, Tunisia<br>
TSYP14 IEEE RAS × IEEE AESS Technical Challenge, final phase, December 2026<br>
Code, 3D files and simulation: https://github.com/BachaBey/Living-Map-TSYP14</p>

<p class="abstract"><b><i>Abstract</i>—</b>Robots searching a collapsed industrial building have no GPS, lose radio contact
behind walls and debris, and lose what they learned when they fail. Living Map gives the site its own
spatial memory. A tracked Writer robot (YDLIDAR G4, Raspberry Pi 4 running ROS 2 with SLAM, Nav2 and
frontier exploration, USB camera, MQ-2 gas sensor) explores the ground floor, detects victims (alive or
unresponsive), fire and gas, and drops numbered ESP-NOW beacons at each event and wherever the link to
the last beacon weakens. Each beacon stores the path from the previous one as FORWARD/TURN primitives,
so the chain is both a radio relay and a recorded trail. A Paired Entry Beacon (PEB) at the entrance
defines the local origin and stores every event; its outside half converts positions to GPS and
publishes them over 4G and MQTT to a web Command Post. The Command Post shows a live 3D map and, after
the operator's approval, dispatches identical Executor robots that follow the beacon trail and act:
a first-aid kit, a marker, or an extinguisher ball. This report describes the system as built for the
final phase (mechanics, electronics, firmware, software, networks, frame format and failure handling)
and the validation status of each part.</p>

<p class="keywords"><b><i>Index Terms</i>—search and rescue, multi-robot systems, GPS-denied localization, SLAM,
ROS 2, ESP-NOW, beacon relay, spatial memory.</b></p>

## 1. The problem

The scenario is **Urban Search and Rescue (USAR)** [1] on the ground floor of a collapsed or burnt
industrial building. Before rescuers go in, they need to know **where the victims and the hazards
are**. The building makes this hard:

- **No GPS.** Satellite signals do not reach inside, so a robot must build its own position.
- **No network.** Walls, steel racks and debris block radio. A robot loses contact with the outside
  after a few rooms.
- **No map.** Racks have collapsed, rubble and smoke are everywhere. No plan of the building matches
  what is there now.

There is a fourth problem, the one the challenge names "spatial memory": **when a robot fails or
leaves, everything it learned disappears with it.** A second robot has to explore again from zero.

The challenge rule adds a constraint: **robots never talk to the Command Post directly.** Every
message goes through an Outside Network Area (ONA).

## 2. Our solution in one page

We give **the site itself a memory**, made of small radio beacons dropped on the floor.

- The **Writer** robot explores alone. It builds a map with its LiDAR, detects events (living
  victim, unresponsive victim, fire, gas leak) and drops a **beacon** at every event and wherever
  the radio link to the last beacon gets weak.
- Each beacon stores **one frame**: what was found, when, and the **path from the previous beacon**
  as FORWARD and TURN steps. The chain of beacons is therefore both a **radio relay** back to the
  entrance and a **recorded trail** through the building.
- At the entrance, the **Paired Entry Beacons (PEB)** link the inside to the outside: PEB-Inside is
  the origin (0, 0) of the map and stores every event; PEB-Outside has a GPS fix and a 4G modem. A
  short cable joins the two halves through the doorway.
- The **Command Post** is a web application. It shows the live 3D map built while the Writer
  explores, places every event on a GPS map, and pops up each new event. The operator clicks
  **OK** and an **Executor** is sent.
- The **Executors** are identical robots. Each one is briefed by PEB-Inside when it enters, follows
  the beacon trail to the event, checks the event with its own sensors and acts: it drops a
  first-aid kit next to a living victim, a light marker at a gas leak or by an unresponsive victim,
  or rolls an extinguisher ball into a fire.

Nothing is lost when a robot fails: every event lives in its beacon, in PEB-Inside and at the
Command Post.

![The final Writer, side view: tracks, YDLIDAR G4, USB webcam, beacon rack](img/photo_side.jpg)

![The final Writer, front view: USB webcam, LiDAR, beacon rack (yellow)](img/photo_front.jpg)

## 3. System architecture

The system has three tiers.

```
 INSIDE (no GPS, no network)                                    OUTSIDE NETWORK AREA
 Writer ──ESP-NOW── beacon ── beacon ── … ── PEB-Inside ══cable══ PEB-Outside ──4G·MQTT── Command Post
 Executor ─ follows the trail ──────────────┘   (origin 0,0)        (GPS)                   (web app)
```

| Tier | Nodes | Link |
|---|---|---|
| Inside the zone | Writer, Executors, beacon mesh, PEB-Inside | ESP-NOW (2.4 GHz, Wi-Fi channel 1) |
| Entrance | PEB-Inside ⇄ PEB-Outside | UART cable, 1–1.5 m, through the doorway |
| Outside network area | PEB-Outside, MQTT broker, Command Post | 4G LTE (or 2G / Wi-Fi hotspot) + MQTT |

**Data flows up**: event frames, map tiles and robot poses travel from the Writer, hop by hop
through the beacons, to PEB-Inside, up the cable to PEB-Outside, and are published to the broker;
the Command Post subscribes. **Orders flow down** the same path: the Command Post publishes a
GO_TRIGGER, PEB-Outside sends it down the cable, and PEB-Inside floods it into the mesh. There is
never a direct link between a robot and the Command Post.

![Network topology](img/network-topology.png)

## 4. The robots: mechanical design

Both robot types share **one tracked platform**, so there is a single spare-part list.

### 4.1 Chassis and drive

- **3D-printed tracked chassis** (PLA/PETG). Tracks keep traction on loose ground, cross small
  debris and gaps, and let the robot **turn in place** in narrow aisles between racks. Every part
  can be reprinted in a few hours, so the robot is cheap to repair after a mission.
- **Two 25GA-370 12 V gear motors with Hall encoders**, one per track.
- Footprint about 30 × 26 cm; the LiDAR sits on top, at 15 cm, with a clear 360° view.

### 4.2 Writer payload: beacon magazine and deposit mechanism

The Writer carries two printed stacks at its exit end: **black for the beacons** (two columns; the
prototype carries 2 × 2, a taller stack holds more) and **red for the PEB pair**.

A **rack and pinion** driven by a **28BYJ-48 stepper** (ULN2003 driver, controlled by the ESP32)
pushes the beacons out of the back of the robot, onto the path it has already covered:

| Step | Rack movement | Time |
|---|---|---|
| Beacon 1 of a pair | +½ turn (1024 steps) | 2.6 s |
| Beacon 2 of a pair | +½ turn | 2.6 s |
| Reset after every 2nd beacon | −1 turn, back to its start | 5.1 s |

The beacon count is stored in the ESP32's flash, so it survives a reset. A drop requested while the
rack is moving is queued.

### 4.3 Executor payload

- **First-aid kit drum** (6 kits), turned by a stepper with an optical home sensor: one kit next to
  each living victim.
- **Light-marker dropper**: marks a gas leak or a possible body for the human rescuers
  (white = first aid, red = victim detected, amber = gas detected).
- **Extinguisher-ball lane** (2 balls) with a servo door: the Executor stops about 1.9 m from the
  fire and rolls one ball into it.
- **Flame sensor** at the front, to confirm a fire before rolling a ball.

![Writer exploded view](img/robot_exploded.png)

![Executor exploded view](img/executor_exploded.png)

## 5. Electrical design and power

### 5.1 Power budget

Each robot runs on a **3S lithium-ion pack**: three INR18650-35E cells, 3400 mAh, 10.8 V nominal,
**36.7 Wh**.

| Load | Average power |
|---|---|
| Track motors (2 × 25GA-370) | 10 W |
| Raspberry Pi 4 (ROS 2, SLAM, vision) | 5 W |
| YDLIDAR G4 | 2.5 W |
| Camera | 1 W |
| ESP32 + IMU + magnetometer + stepper | 1.5 W |
| **Total** | **≈ 20 W** |

With about 80 % of the pack usable (29 Wh), the autonomy is **29 Wh ÷ 20 W ≈ 85 minutes**.

### 5.2 Power tree and protection

```
3S pack ─► 3S BMS ─► rocker switch (emergency stop) ─┬─► 10 A fuse ─► 2 × BTS7960 ─► motors
                                                     └─► buck 5.1 V ─► Raspberry Pi 4 (+ LiDAR, camera)
                                                                     └─► ESP32 (IMU, magnetometer, stepper)
```

- The **BMS** balances the cells and cuts over-charge, over-discharge and short circuits.
- The **rocker switch** is the emergency stop.
- The **motor branch** has its own 10 A fuse and two **BTS7960 (IBT-2)** H-bridges, one per motor,
  driven at 20 kHz. We replaced the original L298N: its voltage drop left too little torque to
  turn the tracked robot in place.
- The **electronics branch** has a buck converter at 5.1 V. The LiDAR needs its own 5 V ≥ 1 A
  supply; on the Pi's USB port alone it dropped from 7 Hz to about 5 Hz with checksum errors.
- Separate returns and bulk capacitors keep motor current dips from resetting the Pi.

### 5.3 Battery monitoring

The ESP32 measures the pack through a resistor divider on an ADC pin and sends the level in a
**heartbeat every 10 seconds** (STATUS_UPDATE frame). At a critical level the robot stops, sends a
"robot down" EVENT_BEACON about itself, and spends its last energy as a relay in the mesh.

## 6. Low-level control: the robot ESP32

The robot ESP32 (`robot/Firmware/base_controller`, PlatformIO, Arduino core) does everything that
needs hard timing, and is also the robot's radio on the beacon mesh.

### 6.1 Wiring

| Function | Pins |
|---|---|
| Left BTS7960 | EN 25, RPWM 26, LPWM 27 |
| Right BTS7960 | EN 14, RPWM 33, LPWM 32 |
| Encoders | left A/B 16/17, right A/B 18/19 (3.3 V) |
| IMU MPU-6050 + magnetometer GY-271 | I²C SDA 21, SCL 22 |
| Beacon stepper (ULN2003) | IN1–IN4 = GPIO 13, 23, 4, 5 |

### 6.2 Track speed control

- **Quadrature encoders** counted in interrupts. Calibration by a 1 m push: 890 counts/m left,
  831 counts/m right.
- One **PID speed loop per track**: feed-forward (measured slope: 0.18 PWM per mm/s, running floor
  PWM 85, breakaway PWM 125) plus a PI correction, with a deadband so the motors never sit at a
  PWM that does not move them.
- **Command watchdog**: if no speed command arrives for 500 ms, the motors stop. A crashed Pi or a
  cut cable can never leave the robot driving.
- **Turning in place** uses a dedicated PWM, because a tracked robot needs much more torque to
  skid-turn than to drive straight; arcs barely rotate it.

### 6.3 IMU

The MPU-6050 is read at 50 Hz. At boot, the gyro is calibrated for 2 s while the robot stands
still (the user manual says "do not move it for 5 s"). The GY-271 magnetometer gives the absolute
heading **ψ** at the entrance, used by the frame translation (section 17).

### 6.4 Serial protocol with the Raspberry Pi (115 200 baud, text lines)

| Direction | Line | Meaning |
|---|---|---|
| Pi → ESP32 | `V <l_mm_s> <r_mm_s>` | track speed set-points |
| | `S`, `R`, `G` | stop, reset odometry, recalibrate gyro |
| | `B` | push out the next beacon |
| | `N <count>`, `M <steps>` | set the beacon count, jog the rack |
| | `L <mac> <seq> <t> <type> <value> <primitives>` | load the next beacon by radio (section 11.4) |
| | `T …` / `P …` | map tile / pose to broadcast on the mesh |
| | `H <pct>`, `D [seq]` | battery level for the heartbeat, mission done |
| ESP32 → Pi | `E <t> <encL> <encR> <vL> <vR>` | encoders and measured speeds |
| | `I <t> <gx gy gz> <ax ay az>` | IMU |
| | `O <mission> <target>` | a GO_TRIGGER for this robot |
| | `F <rssi> <mac> <frame>`, `Q <rssi> <mac>` | a beacon frame heard, with its signal strength |
| | `# …` | status, e.g. `# beacon deposited, total 3`, `# load ok` |

### 6.5 Radio role

The same ESP32 runs **ESP-NOW** on Wi-Fi channel 1. It broadcasts map tiles and poses, sends the
heartbeat every 10 s, loads beacons before a drop, and reports every frame it hears with its
**RSSI** (taken from the Wi-Fi promiscuous callback). Its message counter is kept in flash across
resets, so frame identifiers stay unique. The PlatformIO environments `writer` (ID 0x01) and
`executor` (ID 0x80) build the same code with a different robot ID.

## 7. High-level software: ROS 2 on the Raspberry Pi

- **Raspberry Pi 4 (4 GB)**, Raspberry Pi OS 64-bit. Pi OS has no ROS packages, so **ROS 2 Jazzy runs
  in Docker** [2] (image with slam_toolbox [3], robot_localization [4], Navigation2 [5] and the YDLIDAR SDK). The
  container starts at boot; the code is mounted from the host, so a deploy is just a copy.
- Fixed device names with **udev rules**: `/dev/esp32` and `/dev/lidar` by USB port, since both use
  the same CP2102 chip and serial number.
- Package `living_map_base`, our nodes:

| Node | Role |
|---|---|
| `base_bridge` | `/cmd_vel` → `V` lines; `E`/`I` lines → `/odom`, `/imu`; reconnects to the ESP32 by itself; forwards `/esp32_tx` lines and publishes the ESP32's radio lines on `/esp32_rx` |
| `ekf_node` (robot_localization) | fuses encoder speed and gyro rate |
| `slam_toolbox` | LiDAR SLAM, the map and the robot pose |
| Nav2 | path planning and following |
| `frontier_explorer` | picks where to explore next |
| `map_tiler` | cuts the SLAM map into tiles for the radio |
| `beacon_link` | decides beacon drops, builds the frames, loads the beacons, rebuilds the trail |
| `mqtt_test_bridge` | test only: sends the map straight to a broker (not part of the mission chain) |

Launch files: `robot.launch.py` (base, EKF, LiDAR, SLAM, tiles, beacons), `writer_explore.launch.py`
(plus Nav2 and the explorer), `demo.launch.py` (the small-room demonstration).

## 8. Localisation and mapping

### 8.1 Odometry fusion (EKF)

The Extended Kalman Filter (robot_localization [4], 30 Hz, 2D mode) takes **forward speed from the
encoders** and **turn rate from the gyro only**. Tracks skid when they turn, so encoder-derived
turn rate is wrong. Fusing it made a straight drive read as a 22° turn and smeared the map.

The tracks also **slip about 40 %** in a straight line on smooth floor (54 cm of track for 31 cm of
real travel), so encoder distance over-estimates. We therefore make SLAM trust scan matching more
than odometry.

### 8.2 SLAM

**slam_toolbox** [3] (online, asynchronous) builds a 5 cm occupancy grid from the **YDLIDAR G4**
(360°, up to 12 m, 230 400 baud):

- a new scan is processed every 0.1 m or 0.1 rad of motion;
- the correlative scan matcher searches a 1 m window, which absorbs the odometry error;
- loop closure is on, so the map snaps back together when the Writer returns to a known place.

The map frame of SLAM starts where the Writer starts: at PEB-Inside, the origin (0, 0) of the local
frame, facing into the building.

## 9. Autonomous navigation and exploration

### 9.1 Nav2

- **Planner**: NavFn (grid Dijkstra/A*) on the global costmap built from the SLAM map.
- **Controller**: Regulated Pure Pursuit [6] at 0.15 m/s (slower driving gives cleaner SLAM with a
  5 Hz LiDAR), look-ahead 0.5 m, **rotate in place** whenever the heading error exceeds 20°,
  because the tracked robot cannot steer by arcs.
- **Costmaps**: obstacle layer from the LiDAR, inflation 0.35 m, footprint 30 × 26 cm.
- Tuned for the Pi 4: controller at 5 Hz and local costmap at 3 Hz with SLAM running, transform
  tolerance 1.0 s.

### 9.2 Frontier exploration

`frontier_explorer` repeatedly picks the **nearest reachable frontier** [7]: a free cell next to
unknown space. "Nearest" is measured by **breadth-first search along free space** from the robot,
not in a straight line, so a frontier behind a wall is not chosen first.

- frontiers smaller than 6 cells, or closer than 0.5 m (inside the LiDAR's blind zone), are skipped;
- a goal that fails, or takes more than 60 s, is blacklisted with a 0.4 m radius;
- a goal counts as reached only if the robot really is near it;
- after 3 rounds with no frontier left, exploration is complete and the Writer **drives back to the
  PEB** at the origin.

### 9.3 Executor navigation

The Executor runs the same SLAM and Nav2 stack. Its goals come from the **beacon trail**: chaining
the path steps of the stored frames gives every beacon's position (section 17.1). It drives beacon
to beacon in drop order; a **rising RSSI** of the next beacon confirms that it is getting close, so
its position error never accumulates over the whole trail.

## 10. Event detection: computer vision and gas

### 10.1 Pipeline

`computer_vision/victim_fire_demo.py` runs on the Raspberry Pi with a USB webcam (or the Pi
camera). It is built for low latency on a Pi 4:

- a **capture thread** keeps only the newest frame, so frames never queue up;
- the neural network runs in **its own thread**, at most about 3 times per second; between
  detections, the last boxes are reused;
- **YOLOv8n-pose** [8] at 320 × 320, exported to **NCNN** (the fast CPU format on ARM);
- all analysis runs at 10 Hz or less, whatever the camera frame rate;
- the annotated frames are served as an **MJPEG stream** on port 8090, which the Command Post can
  show next to the map.

### 10.2 Victim: alive or unresponsive

1. **Person detection and posture**: YOLOv8n-pose gives a box and 17 body keypoints. The torso
   angle tells whether the person is **lying** (more than 55° from vertical).
2. **Gross motion**: frame differencing inside the box, compared with a background patch to cancel
   camera shake. Motion over several consecutive ticks (about 0.6 s) means the person is **moving**,
   therefore **alive**.
3. **Breathing**, for a still person: dense optical flow (Farnebäck) on the torso region, locked while the
   person stays still. The vertical flow is recorded over a 16 s window, and its spectrum (FFT) is
   searched for a peak in the **breathing band, 0.1–0.7 Hz** (6–42 breaths per minute), compared
   with the noise band (0.9–3 Hz). A strong peak in 4 of the last 5 analyses = **breathing**.
4. **Verdict**: moving or breathing → **victim alive** (event 0x03). Lying, no motion and no
   breathing signal for 20 s → **victim unresponsive** (event 0x04). It is flagged for a human
   check, never declared dead by the robot.

When a new person appears, the camera script asks the robot to **hold still for 15 s**: breathing
analysis needs a steady camera.

### 10.3 Fire

- A **colour heuristic** at 5 Hz on a 320-pixel-wide copy: flame pixels must pass rules in both
  **HSV** (hue, saturation, brightness) and **YCrCb** (red chroma above blue, luminance above
  average), and cover a minimum area.
- **Flicker**: flames change from frame to frame; a static orange object does not. A fire is
  confirmed after 3 hits in the last 6 runs.
- An optional trained fire model (YOLO, NCNN) can confirm it as well (2 hits in the last 3 runs).

### 10.4 Gas

An **MQ-2** gas sensor (LPG, methane, smoke) on the ESP32's ADC, with a threshold. The reading is
scaled to the frame's `event_value` (severity 0–255).

### 10.5 From detection to beacon

The camera script sends each event to `beacon_link` on the same Pi (UDP port 5005). `beacon_link`
ignores repeats of the same event type within 30 s or within 1 m of where it was already marked,
then drops an event beacon on the spot (section 11).

## 11. Beacon deposition: when, where and how

### 11.1 Two drop rules

1. **An event is found.** The Writer stops and drops an **event beacon** on the spot. Its last
   path step leads the Executor exactly there.
2. **The mesh is fading.** The Writer tracks the smoothed **RSSI** of the strongest beacon behind
   it. Below **−80 dBm** (ESP-NOW fails near −90 dBm) it drops a **connectivity beacon**.

So there is **no fixed spacing**: beacons go where walls, racks and corners actually weaken the
signal. A minimum spacing (1 m) avoids drops in a cluster.

### 11.2 Magazine budget

With **two beacons left**, the Writer keeps them for events and goes back to the PEB to reload.

### 11.3 The path between beacons

`beacon_link` records the Writer's SLAM path since the last beacon, simplifies it with the
**Ramer–Douglas–Peucker** [9] algorithm (tolerance 10 cm) and turns each segment into **TURN** (signed
degrees, counter-clockwise positive) and **FORWARD** (cm) steps. Steps longer than 255 cm or turns
beyond ±127° are split. Each step is rounded, and the rounding is carried into the next step, so
the error does not build up along the chain.

### 11.4 Loading the beacon by radio

The beacons are **numbered and loaded in the magazine in order**, so the Writer always knows which
beacon drops next and its MAC address. Before the rack pushes it out:

1. the Pi sends an `L` line with the beacon's MAC and the frame;
2. the ESP32 sends a **LOAD** packet to that MAC, repeated every 300 ms;
3. the beacon stores the frame and answers **LOAD_ACK**;
4. only then does the rack push the beacon out (`B`).

A loaded beacon refuses any other frame, so a beacon can never be overwritten by mistake.

### 11.5 Next version: loading through the slot

We compared three ways to load only the beacon in the slot:

| Option | Wrong beacon loaded? | Cost per beacon |
|---|---|---|
| A · Reed switch + radio | detected, the drop stalls | 6.99 TND |
| **B · Contact pads (chosen)** | impossible: only the beacon in the slot is powered | 3.0–3.7 TND |
| C · IR code | a neighbour cannot answer | 7.93 TND |

With **contact pads**, the frame never goes over the radio, so another Writer nearby cannot
interfere. IR code is the fallback.

## 12. The beacons

![Beacon exploded view](img/beacon_exploded.png)

| Part | Role |
|---|---|
| ESP32 | ESP-NOW radio: stores its frame, rebroadcasts it, relays the mesh |
| 18650 Li-ion cell, 3400 mAh | one cell, about 28 h of continuous relaying |
| ON/OFF switch + resistor divider | the battery level on an ADC pin, for the low-battery status |
| Status LED | steady = OK, blinking = low battery |
| Buzzer | rescuers find the beacon by ear in smoke |
| Number + ID label on the lid | its place in the magazine (loading order) |
| Printed case 75 × 55 × 25 mm | fits the magazine columns |

**Autonomy.** With the radio always listening, an ESP32 draws about 110 mA on average:
3400 mAh ÷ 110 mA ≈ 31 h; we state **about 28 h** to keep a margin. A beacon sends a **low-battery
status** long before it is empty, so a Writer can replace it with an exact copy (section 20).

The beacon firmware (`firmware/beacon`) builds for ESP32 and ESP8266 from the same core logic
(`beacon_core.h`); only the platform layer differs. An empty beacon stays silent until it is loaded.

## 13. The inside network: ESP-NOW mesh

**ESP-NOW** is Espressif's connectionless protocol [10] on the 802.11 radio: no access point, no
association, frames of up to 250 bytes, about 1 ms latency. Every node in range hears every
broadcast, so beacons join the mesh one by one, just by being switched on and dropped.

**Rules of every beacon and of PEB-Inside:**

1. **Rebroadcast its own frame every 3 s.** Neighbours measure its RSSI (the Writer's drop rule)
   and the frame stays fresh.
2. **Relay rule:** drop a frame with a bad checksum or length; drop a frame already seen (same
   type, origin and message ID) in the last 60 s; otherwise remember it, **decrement the TTL**
   and relay it if the TTL is still above 0.
3. **Dedup entries expire after 60 s**, so every frame **re-floods the whole mesh about once a
   minute**. A robot or a replacement PEB that arrives later still receives everything. The cache
   holds 512 entries, enough for the Writer's live map traffic (5 tiles + 2 poses per second, about
   420 keys a minute).

Frames flood toward the entrance; orders flood back the same way. The TTL (8 hops) bounds the
flood.

## 14. The radio frame format

One format for every device: `firmware/shared/living_map_protocol/src/lm_frame.h` (C++, used by the
beacons, the PEB and the robot ESP32), mirrored in the Command Post decoder (`frames.js`), the robot
side (`beacon_link.py`) and the tools. The full specification is
[docs/protocol/frame-format.md](../protocol/frame-format.md). All fields are big-endian; the last
byte is the XOR of all previous bytes.

**Common header (5 bytes):** `frame_type`, `origin_id`, `msg_id` (2 B), `ttl`. A frame is identified
by (type, origin, msg_id).

**Identifiers:** 0x00 Command Post, 0x01–0x7F Writers, 0x80–0xFE Executors, 0xFF all robots.

### 14.1 EVENT_BEACON (0x01), 14 + 2N bytes

| Field | Size | Meaning |
|---|---|---|
| header | 5 B | origin = the Writer |
| seq_num | 1 B | drop order (1 = first beacon after the PEB) |
| timestamp | 4 B | seconds since the Writer's GO order |
| event_type | 1 B | 0 connectivity, 1 gas, 2 fire, 3 victim alive, 4 victim unresponsive, 5 robot down |
| event_value | 1 B | severity 0–255 |
| N | 1 B | number of path steps |
| steps | 2 B × N | FORWARD cm / TURN ° from the previous beacon |
| checksum | 1 B | XOR |

It answers the three questions of the challenge: **what** (event and severity), **where** (the path
from the previous beacon) and **when** (the timestamp). Up to 118 steps fit in one ESP-NOW packet.
The path size depends on the **spacing between beacons**, not on the distance from the entrance.

Example, the frame in beacon 3:
`01 02 00 2A 08 03 00 00 00 7B 03 00 02 00 C8 01 5A CB` = an event frame from Writer 2, message 42,
8 hops left, 3rd beacon of the run, 123 s after GO, victim alive, path from beacon 2: FORWARD 200 cm,
TURN +90°, checksum.

### 14.2 Other frames

| Type | Size | Use |
|---|---|---|
| GO_TRIGGER 0x02 | 8 B | Command Post order: target robot, mission code (0x00 explore, 0x01–0x05 handle that event type / take over, 0x80 repair) |
| STATUS_UPDATE 0x04 | 8 B | 0x01 beacon low battery, 0x02 robot heartbeat (every 10 s, with the battery %), 0x03 mission done |
| MAP_TILE 0x05 | 73 B | a 0.8 m × 0.8 m tile of the live map: 16 × 16 cells of 5 cm, 2 bits each (unknown, free, wall) |
| POSE 0x06 | 14 B | Writer position (cm), heading (0.01°), time; 2 per second |
| LOAD 0x10 / LOAD_ACK 0x11 | — | beacon loading, addressed by MAC |

Map tiles and poses are relayed but **never stored**: the Writer resends changed tiles, nearest
first, at 5 per second, and slowly refreshes the others.

## 15. The Paired Entry Beacons (PEB)

The PEB pair rides in the Writer's red stack and is dropped at the entrance before the exploration.
The two halves are ESP32 boards joined by a **UART cable** (115 200 baud, frames wrapped as
`0x7E, length, frame`; a 0-length packet is a keepalive every 5 s; a receiver resyncs on its own
after noise because only valid frames are accepted).

Both halves use the **beacon case**: PEB-Inside is a normal beacon (one 18650 cell, ESP32), PEB-Outside adds the 4G LTE + GNSS modem and its antenna and carries two cells for the modem's 2 A peaks.

![PEB pair, exploded: PEB-Inside (left, a normal beacon) and PEB-Outside (right, + 4G/GPS modem, 2 cells) joined by the UART cable](img/peb_exploded.png)

**PEB-Inside** (`firmware/peb/src/inside`):

- relays the mesh like a beacon;
- sends every new frame up the cable;
- **stores every EVENT_BEACON** (one copy per origin and message), when each beacon was last heard,
  and low-battery reports;
- on a GO_TRIGGER from the cable, floods it into the mesh, then **briefs** the target robot the
  first time it hears it: it replays the stored frames, with TTL 1 so beacons do not relay them, in
  drop order, three times, 1 s apart.
  - Event missions: every frame of that event type **and the chain of beacons leading to it**
    (each frame's path starts at the previous beacon, so the Executor needs the whole chain).
  - Repair: the frames of beacons that reported a low battery in the last 2 minutes or have not been
    heard for 3 minutes.

PEB-Inside is also the **origin (0, 0)** of the local frame: the Writer starts its trail there.

## 16. The outside network: 4G and MQTT

**PEB-Outside** (`firmware/peb/src/outside`) is an ESP32 with a **4G LTE modem with GNSS** (the
firmware also supports a 2G SIM800L/SIM808 or a Wi-Fi hotspot, chosen at build time). It runs on
two 18650 cells, since the modem draws 2 A peaks.

It talks **MQTT** [11] to a broker, one topic tree per entrance:

| Topic | Direction | Content |
|---|---|---|
| `livingmap/<entrance>/up` | PEB → Command Post | every frame from the cable, raw bytes |
| `livingmap/<entrance>/down` | Command Post → PEB | GO_TRIGGER frames (only valid ones from origin 0x00 are accepted) |
| `livingmap/<entrance>/status` | retained | `online`, `offline` (MQTT last will), `inside-silent` (no cable traffic for 15 s) |
| `livingmap/<entrance>/gps` | retained | `lat,lon` of the PEB |

Why this design:

- **Outbound only.** The PEB and the Command Post both dial out to the broker. Carrier NAT on the
  4G link does not matter, and a new entrance needs no change at the Command Post.
- **Instant PEB alarm.** The broker publishes the PEB's **last will** the moment it drops off.
- **No frame lost.** The modem and MQTT run in their own FreeRTOS task; up frames wait in a
  48-frame queue while 4G is down. If it overflows, the oldest frame is dropped, which is safe
  because the beacons re-flood every minute.
- PEB-Outside also re-broadcasts GO_TRIGGERs on ESP-NOW to the robots **waiting outside**.

## 17. Frame translation: robot steps to GPS

Translation happens **once, in PEB-Outside** (and identically in the Command Post's decoder).
Robots and beacons never need GPS inside.

**a. Chain the path** from PEB-Inside, origin (0, 0), heading θ = 0 along the local x-axis:

```
FORWARD d :  x += d·cos θ ,  y += d·sin θ
TURN α    :  θ += α                      (counter-clockwise positive)
```

Each beacon's steps continue from where the previous beacon's ended, which gives every beacon's
local position (x, y).

**b. Rotate by ψ**, the heading of the local x-axis measured from east by the Writer's **GY-271
magnetometer** at the entrance, corrected for the magnetic declination (about +3–4° east in
Tunisia):

```
E = x·cos ψ − y·sin ψ
N = x·sin ψ + y·cos ψ
```

**c. Offset from the PEB's GPS fix** (φ₀, λ₀) with the flat-earth approximation, accurate to
centimetres over the size of a building (Rₑ = 6 371 km):

```
φ = φ₀ + N / Rₑ
λ = λ₀ + E / (Rₑ · cos φ₀)
```

## 18. The Command Post

A **web application** (React 18 + Vite) that runs in any browser: laptop, tablet or phone.

- **Live 3D map** (three.js): built from MAP_TILE messages as the Writer explores: walls extruded,
  floor, the PEB, the Writer's pose, the beacon trail. Every beacon appears where it was dropped,
  labelled B1, B2…, with a pulsing ring; it turns black if it is lost. Each event has an info card.
- **GPS map** (Leaflet): anchored on the PEB's fix, one marker per event (section 17).
- **Event workflow**: a **popup and a beep** for each new event. The operator clicks **OK** and the
  Command Post sends a GO_TRIGGER to an idle Executor. The event list is sorted by urgency:
  living victims first, then unresponsive victims, fires, gas leaks.
- **Robots**: cards with battery level, Explore / Repair / Take over buttons.
- **Alerts**: beacon lost (not heard for 3 min), robot silent (30 s) or down, PEB-Inside or
  PEB-Outside offline.
- **Camera panel**: the Writer's annotated camera stream next to the map (demonstration).
- **Demo mode** (`?demo` in the URL): simulates PEB-Outside with a hidden floor plan, so the whole
  workflow can be shown without robots.
- All communication sits in one layer (`src/lib/site.js`) over **MQTT on WebSockets** (mqtt.js);
  raw frames are decoded in `src/lib/frames.js`.

![Command Post](img/command_post.png)

## 19. The Executor mission

1. The operator confirms an event; the GO_TRIGGER (target Executor, mission = event type) goes down
   through the broker, PEB-Outside and the cable.
2. The Executor enters at the same point as the Writer. Its heartbeat tells PEB-Inside it is inside;
   **PEB-Inside briefs it** with the event frames and the beacon chain leading to them.
3. It marks the event **in progress** and drives **beacon to beacon** in drop order; the rising
   signal confirms each beacon.
4. At the event it **checks again** with its own camera, gas sensor and flame sensor, then acts:

| Event | Action |
|---|---|
| Victim alive | drops a first-aid kit next to the person |
| Victim unresponsive | drops a "victim detected" light marker (red) |
| Fire | stops about 1.9 m away, rolls one extinguisher ball into the fire |
| Gas leak | drops a "gas detected" light marker (amber) |

5. It sends **mission done** (STATUS_UPDATE 0x03); the Command Post marks the event done. Events
   already in progress or done are skipped; with its list or payload empty, it returns to the PEB.

## 20. Failure cases and recovery

**No single failure loses the map**: every event lives in its beacon, in PEB-Inside and at the
Command Post.

| Failure | Detected by | Fixed by |
|---|---|---|
| Robot battery | heartbeat every 10 s, then a "robot down" frame | it becomes a relay; a robot of the same type takes over, briefed by PEB-Inside |
| Beacon battery | low-battery status, LED blinks | a Writer drops an exact copy (same identifier) next to it |
| Beacon lost | its frame not heard for 3 min (re-flood every 60 s) | repaired from PEB-Inside's store; an Executor on its way crosses the gap by dead reckoning |
| PEB lost / cable cut | the halves stop hearing each other; MQTT last will: instant alert | a spare pair at the same entry point, so the origin is unchanged; its store refills in about 1 min |
| 4G down | broker status, queue | frames wait in the 48-frame queue; the mesh re-floods anyway |
| Robot ↔ Pi link | 500 ms command watchdog | motors stop |

## 21. Simulation and tools

- **Gazebo factory scenario** (`simulation/factory_environment_simulation`): a damaged warehouse
  with racks, debris, victims, fires and a gas leak, used to develop the mission.
- **Mission viewer** (`simulation/mission_viewer/LivingMap.exe`, Windows): a 60-second animated
  mission with both robots, the beacon drops and the live map; the demo video in
  `docs/demo/demo_mission.mp4` comes from it.
- **Mesh monitor** (`tools/roidome_tui`, Rust terminal UI): decodes every ESP-NOW frame live.
- **Frame builder** (`tools/lmframe.py`) and **mesh simulator** (`mesh_sim.py`).
- **Host tests**: the beacon and PEB logic are compiled and tested on a laptop, no board needed.

## 22. Validation status

| Part | Status |
|---|---|
| Motors, BTS7960 drivers, encoders, speed loop | tested on the robot |
| IMU, EKF, LiDAR, SLAM map of a room | tested on the robot |
| Nav2 + frontier exploration | autonomous runs on the robot in a test room |
| Beacon rack: drop cycle, count in flash | tested on the robot |
| Live map Writer → MQTT → Command Post (test bridge) | tested over a phone hotspot |
| Computer vision (victim alive / unresponsive, fire) | tested on the Pi with a webcam |
| Beacon and PEB firmware | builds for ESP32 / ESP8266, logic host-tested; ESP8266 mesh testbed run on boards |
| Robot ↔ beacon radio loading, PEB on 4G | built and compiled; hardware test in progress |
| MQ-2 gas event | event path tested end to end with a simulated reading; sensor reading on the ESP32 to integrate |
| Executor robot | same platform as the Writer; payload modules designed and simulated |

The real-robot demonstration (`docs/demo/`, runbook in [docs/DEMO.md](../DEMO.md)) shows the Writer
exploring a test room on its own, the camera detections, the beacon drops and the live map on the
Command Post.

## 23. Lessons learned on the real robot

- **Check the power before the code.** A 12 V 100 mA adapter cannot drive motors; a 3S BMS wired
  wrong kept cutting the output. Several "software bugs" were power problems.
- **Tracked robots must turn in place, with torque.** With the L298N the robot could not turn at
  all; two BTS7960 fixed it. Arcs barely rotate a tracked robot, so Nav2 rotates in place.
- **Do not fuse the encoder turn rate.** Skidding tracks make it wrong; the gyro alone gives the
  heading.
- **Trust the LiDAR over the wheels.** With 40 % track slip, SLAM must rely on scan matching.
- **A Pi 4 is busy.** SLAM, Nav2 and vision together forced lower controller rates, an NCNN
  model at 320 px and a vision pipeline that drops old frames.
- **One owner per serial port.** Two programs reading the ESP32 port produce garbage that looks like
  a baud-rate problem.
- **A stepper on a weak 5 V rail browns out the ESP32.** We drive one coil at a time and switch the
  coils off whenever the rack is not moving.

## 24. Future work

- Contact pads in the magazine slot (section 11.5).
- Executor built and run on the full mission with the real PEB pair on 4G.
- Thermal camera for victims under smoke; CO₂ sensor for breathing in the dark.
- Encrypted and authenticated frames (ESP-NOW encryption, TLS on the 4G link).
- Several Writers in parallel, each starting its own beacon chain from the PEB.
- Upper floors: a barometer for the floor number in the frame.

## 25. Technology summary

| Domain | Technology |
|---|---|
| Mechanics | SolidWorks, 3D printing (tracked chassis, magazine, payload modules) |
| Actuation | 25GA-370 12 V gear motors + Hall encoders, BTS7960 H-bridges, 28BYJ-48 stepper + ULN2003 |
| Power | 3S Li-ion (INR18650-35E), 3S BMS, fuse, buck converter |
| Sensors | YDLIDAR G4, MPU-6050, GY-271 magnetometer, USB camera, MQ-2 |
| Embedded | ESP32 (Arduino core, PlatformIO), FreeRTOS, ESP-NOW, ESP8266 (beacon variant) |
| Robot software | Raspberry Pi 4, ROS 2 Jazzy in Docker, robot_localization (EKF), slam_toolbox, Navigation2 (NavFn + Regulated Pure Pursuit), Python nodes |
| Algorithms | frontier exploration (BFS), Ramer–Douglas–Peucker, PID with feed-forward, flat-earth geodesy |
| Computer vision | YOLOv8n-pose (Ultralytics) on NCNN, OpenCV optical flow, FFT breathing analysis, HSV/YCrCb flame detection |
| Networking | ESP-NOW mesh with TTL and dedup, UART framing, 4G LTE / GNSS modem (TinyGSM), MQTT with last will, MQTT over WebSockets |
| Command Post | React 18, Vite, three.js, Leaflet (react-leaflet), mqtt.js |
| Tools | Gazebo, Rust (terminal mesh monitor), Python test tools, GitHub Actions |

## References

<ol class="refs">
<li>R. R. Murphy, <i>Disaster Robotics</i>. Cambridge, MA, USA: MIT Press, 2014.</li>
<li>S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, “Robot Operating System 2: Design, architecture, and uses in the wild,” <i>Science Robotics</i>, vol. 7, no. 66, 2022.</li>
<li>S. Macenski and I. Jambrecic, “SLAM Toolbox: SLAM for the dynamic world,” <i>Journal of Open Source Software</i>, vol. 6, no. 61, p. 2783, 2021.</li>
<li>T. Moore and D. Stouch, “A generalized extended Kalman filter implementation for the Robot Operating System,” in <i>Proc. 13th Int. Conf. Intelligent Autonomous Systems (IAS-13)</i>, 2014.</li>
<li>S. Macenski, F. Martín, R. White, and J. Ginés Clavero, “The Marathon 2: A navigation system,” in <i>Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems (IROS)</i>, 2020.</li>
<li>S. Macenski, S. Singh, F. Martín, and J. Ginés, “Regulated pure pursuit for robot path tracking,” <i>Autonomous Robots</i>, vol. 47, 2023.</li>
<li>B. Yamauchi, “A frontier-based approach for autonomous exploration,” in <i>Proc. IEEE Int. Symp. Computational Intelligence in Robotics and Automation (CIRA)</i>, 1997, pp. 146–151.</li>
<li>G. Jocher, A. Chaurasia, and J. Qiu, “Ultralytics YOLOv8,” 2023. [Online]. Available: https://github.com/ultralytics/ultralytics</li>
<li>D. H. Douglas and T. K. Peucker, “Algorithms for the reduction of the number of points required to represent a digitized line or its caricature,” <i>Cartographica</i>, vol. 10, no. 2, pp. 112–122, 1973.</li>
<li>Espressif Systems, “ESP-NOW,” <i>ESP-IDF Programming Guide</i>. [Online]. Available: https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html</li>
<li>OASIS, “MQTT Version 5.0,” OASIS Standard, Mar. 2019.</li>
</ol>
