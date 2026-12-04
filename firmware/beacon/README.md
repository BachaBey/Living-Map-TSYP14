# Beacon firmware

**Owner:** Kais
**Status:** builds for ESP32 and ESP8266, logic host-tested; not yet run on hardware

The droppable radio beacon: stores one EVENT_BEACON frame (v2), broadcasts it
every 3 s and relays mesh traffic (60 s dedup + TTL). An empty beacon is silent
until it is loaded. ESP32 and NodeMCU (ESP8266) share everything except
`src/platform_*.cpp`.

## Wiring

Cell + to VIN/5V, cell - to GND. **Never 3V3. Never USB and cell together.**
No protection board and no battery divider: the beacon cannot report low
battery. Check the cell with a multimeter and swap it at 3.5 V.

Onboard LED (GPIO2), every 3 s: long flash = empty, short flash = loaded.
On power-up the LED means nothing until the first READY.

## Flash, load, erase

```sh
pio run -e esp32   -t upload --upload-port <port>
pio run -e esp8266 -t upload --upload-port <port>
pip install pyserial
./load.py <port> --msg-id 1 --seq 1 --event 2 --value 180 -p F100 -p T90
./load.py <port> --erase
```

Give every beacon a different `--msg-id`. The boot line prints the MAC: label
the board and record it in `docs/hardware/boards.md`.
A loaded beacon refuses any other frame. Erase by the command above, or hold
BOOT/FLASH for 3 s **while it runs** (not while powering up), then release.

## Radio loading

The LOAD / LOAD_ACK packets are described in `include/beacon_core.h`. The
Writer uses them: just before the rack pushes a beacon out, the robot ESP32
(`robot/Firmware/base_controller`, `L` line) sends LOAD with that beacon's MAC
(from the magazine list in `robot/ROS2/src/living_map_base/config/beacon_link.yaml`)
and repeats it every 300 ms until the LOAD_ACK. The MAC inside LOAD is what
selects the beacon. LOAD_ACK is broadcast.
Retrying the same LOAD is safe. A LOAD leaves room for 114 primitives, not 118.
Nothing is authenticated or encrypted.

## Host test

Command at the top of `host_test/test_core.cpp`.
