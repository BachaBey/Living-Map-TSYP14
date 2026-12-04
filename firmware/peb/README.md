# PEB gateway firmware

**Owner:** Kais
**Status:** both halves build for ESP32 and the logic passes host tests.
Not yet flashed or tested on hardware.

The Paired Entry Beacons carry data between the ESP-NOW mesh inside the zone
and the Command Post. Design: report section *Network*, frame format:
[`docs/protocol/frame-format.md`](../../docs/protocol/frame-format.md) (v2).

```
mesh ──ESP-NOW── PEB-Inside ══cable (UART)══ PEB-Outside ──2G/4G or Wi-Fi── MQTT broker ── Command Post
                                                  └──ESP-NOW── robots waiting outside
```

## What each half does

**PEB-Inside** (`src/inside/`)
- Relays mesh frames like a beacon: drops bad checksums and frames seen in
  the last 60 s, decrements TTL, relays if `ttl > 0`.
- Sends every frame that's new to it (not seen in the last 60 s) up the
  cable, except frames from the Command Post. Each beacon therefore reaches
  the Command Post about once a minute.
- Stores every EVENT_BEACON (one copy per `origin_id, msg_id`), when each
  was last heard, and low-battery reports.
- On a GO_TRIGGER from the cable: floods it into the mesh, then **briefs**
  the target the first time it hears any frame from that robot. The brief
  replays the stored frames with `ttl = 1`, so beacons don't relay it, in
  drop order. It's sent 3 times, 1 s apart:
  - `0x01`–`0x05`: every frame of that event type, **plus the chain of
    beacons of the same Writer leading to it**. Each frame's path starts at
    the previous beacon, so the Executor needs the whole chain.
  - `0x80` repair: the frames of beacons that reported a low battery in the
    last 2 min, or haven't been heard for 3 min.
  - `0x00` explore: no brief.
  - `target 0xFF`: briefs right away, without waiting to hear the robot.
- Sends an empty keepalive packet on the cable every 5 s.

**PEB-Outside** (`src/outside/`)
- Publishes every cable frame (raw bytes) to `livingmap/<entrance>/up`.
- Takes frames from `livingmap/<entrance>/down`, accepts only a valid
  GO_TRIGGER from origin `0x00`, broadcasts it 3 times to the robots outside
  and sends it down the cable.
- `livingmap/<entrance>/status` (retained): `online`, `offline` (MQTT last
  will, set by the broker when the PEB drops off) and `inside-silent` (no
  cable bytes for 15 s).
- `livingmap/<entrance>/gps` (retained, `lat,lon`): from the modem's GNSS,
  or from `PEB_FIXED_LAT/LON` when the modem has none.
- The modem and MQTT run in their own FreeRTOS task. Up frames wait in a
  48-frame queue while the link is down; when the queue is full, the oldest
  frame is dropped. That's safe because beacons re-flood every minute.

## Cable

UART2 on both boards, 115200 baud, crossed: Inside TX (GPIO17) → Outside RX
(GPIO16), Inside RX (GPIO16) ← Outside TX (GPIO17), plus GND. Each packet is
`0x7E, len, frame` (`len = 0` is a keepalive). A frame is accepted only if it
passes `lm::isValidFrame`, so the receiver resyncs on its own after noise.

## Uplink choices (`platformio.ini`)

| Env | Modem | Network | GNSS |
|---|---|---|---|
| `outside` | SIM800L | 2G GPRS | none, set `PEB_FIXED_LAT/LON` |
| `outside_sim808` | SIM808 | 2G GPRS | yes |
| `outside_wifi` | none (phone hotspot) | Wi-Fi | none |
| switch the flag to `TINY_GSM_MODEM_SIM7600` / `A7670` | 4G module | LTE | SIM7600: yes |

Modem on UART1 (RX GPIO26, TX GPIO27). Set `PEB_APN` to your SIM's APN.
SIM800L/SIM808 power: run it straight from one 18650 cell (3.4–4.4 V; never
from 5 V, never through the ESP32's 3.3 V regulator), with ≥ 1000 µF next to
the module. It draws 2 A bursts when transmitting.

With `outside_wifi`, ESP-NOW runs on the hotspot's channel, so the beacons
and robots must use that channel too (`PEB_WIFI_CHANNEL`).

## Build, flash, test

```sh
pio run -e inside  -t upload --upload-port <port>
pio run -e outside -t upload --upload-port <port>
pio device monitor -p <port>        # READY / GO / BRIEF / STAT lines

# logic tests on the laptop, no board needed
c++ -std=c++17 -Wall -I include -I ../shared/living_map_protocol/src \
    host_test/test_logic.cpp -o /tmp/peb_test && /tmp/peb_test
```

## Open questions

- **Brief contents.** The spec says the brief replays "the frames whose
  `event_type` matches". This firmware also sends the beacon chain leading
  to each event (see above). The spec should say so.
- **Repair brief.** It replays only the frames to replace. The Writer finds
  its way to each one by following the live beacons.
- **When is a robot "inside"?** The brief is sent the first time
  PEB-Inside hears the target. Robots should send a heartbeat as soon as
  they pass the entrance, rather than waiting up to 10 s.
- **PEB-Inside has no frame of its own to rebroadcast**, so a Writer leaving
  the entrance has nothing to measure RSSI on until it drops its first
  beacon. A periodic PEB frame would need a new status code in the spec.
- **No TLS** on the SIM800 path; topics on a public broker can be read by
  anyone who knows them. That's acceptable for the demo, but not for real use.
- The ESP8266 finding about printing to Serial right after `esp_now_send()`
  hasn't been re-checked on ESP32.
