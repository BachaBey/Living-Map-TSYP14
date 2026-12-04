# Contributing guide

Read this once before your first push.

## 1. Where does my code go?

| You're working on… | Put it in | 
|---|---|
| Writer / Executor robot ESP32 firmware | `robot/Firmware/` (PlatformIO project `robot/platformio.ini`) |
| Robot Raspberry Pi code (ROS 2, keyboard driving) | `robot/ROS2/`, `robot/RaspberryPi/` |
| Command Post (web app) | `command_post/` |
| Beacon firmware (ESP32) | `firmware/beacon/` |
| PEB gateway firmware | `firmware/peb/` |
| Code used by 2+ devices (frame format, …) | `firmware/shared/` — see [`firmware/README.md`](firmware/README.md) |
| Laptop-side tools (monitors, scripts) | `tools/<tool-name>/` |
| Computer vision (event detection from the camera) | `computer_vision/` — see its [README](computer_vision/README.md) |
| Quick hardware trials or throwaway prototypes | `experiments/<short-name>/` with a README saying what it tests |
| Gazebo simulation (worlds, models, scenario scripts) | `simulation/factory_environment_simulation/` — see its [README](simulation/factory_environment_simulation/README.md) |
| 3D models | `mechanical/` (`robot_as_built/`, `design/`, `phase1_design/`) |
| Specs, diagrams, wiring, decisions | `docs/` |

Each firmware folder is a self-contained PlatformIO project. The layout and
the `platformio.ini` template are in [`firmware/README.md`](firmware/README.md).
Put your name as **Owner** in your folder's README when you start.

## 2. Workflow

1. **Never push to `main` directly.** Branch from an up-to-date `main`:
   ```sh
   git switch main && git pull
   git switch -c writer/line-following      # <area>/<short-description>
   ```
   Use the folder name as the prefix: `writer/`, `executor/`, `beacon/`,
   `peb/`, `tools/`, `cv/`, `simulation/`, `mechanical/`, `docs/`, `protocol/`.
2. Commit small, focused changes. Write messages in the imperative, starting
   with the area:
   `writer: add wheel encoder odometry`, `protocol: add ttl to GO_TRIGGER`.
3. Push your branch and open a Pull Request into `main`. Fill in the template,
   especially **how you tested it on hardware**.
4. CI must pass: it builds every PlatformIO project and runs the tool tests.
   Get at least one teammate's review, then **squash-merge** and delete the
   branch.
5. Keep your branch in sync with `git pull --rebase origin main`, and don't
   let a branch live for more than a few days.

## 3. The radio protocol is shared — change it carefully

[`docs/protocol/frame-format.md`](docs/protocol/frame-format.md) is the
single source of truth. Any change to a frame goes in **one PR** that updates
all of these together:

- `docs/protocol/frame-format.md`
- `firmware/shared/living_map_protocol/src/lm_frame.h`
- `tools/roidome_tui/src/frame.rs` (plus its tests)
- `tools/lmframe.py`

Tag every firmware owner as a reviewer, because the change breaks
compatibility for all devices.

## 4. Keep the repo clean

- Don't commit build outputs (`.pio/`, `target/`, `build/`); `.gitignore`
  already covers them.
- Never commit secrets: Wi-Fi passwords, API keys, tokens. Put them in
  `secrets.h` or `.env` (both gitignored) and commit a `secrets.example.h`
  with dummy values.
- Don't commit the challenge brief PDF or large binaries or videos. Link to
  them instead.
- Technical PDFs such as datasheets and wiring diagrams are fine, in `docs/`.
- Don't commit dead code or commented-out blocks "just in case"; git
  remembers.

## 5. Hardware etiquette

- Identify boards by MAC address, not by serial port name. Record every
  board you flash or re-purpose in
  [`docs/hardware/boards.md`](docs/hardware/boards.md) and put a physical
  label on it.
- On macOS, opening a board's serial port resets it (CH340 driver). Close
  monitors before flashing, and close other tools before opening a monitor.
- Hard-won lessons go in the relevant README. Example: on ESP8266, printing
  to Serial right after `esp_now_send()` loses the frame. See
  `experiments/esp8266-mesh-test/README.md`.

## 6. Tools you can use while developing

- `tools/roidome_tui/`: live monitor of all ESP-NOW traffic via a bridge
  board.
- `tools/lmframe.py`: builds frames by hand, injects them into the mesh,
  and provisions beacons.

See [`experiments/esp8266-mesh-test/README.md`](experiments/esp8266-mesh-test/README.md)
for how to run them.
