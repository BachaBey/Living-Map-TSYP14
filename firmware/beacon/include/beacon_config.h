// Beacon configuration. Every value can be overridden with -D in platformio.ini.
#pragma once

#ifndef BEACON_CHANNEL
#define BEACON_CHANNEL 1            // must match the PEB and the robots
#endif
#ifndef BEACON_TX_DBM
#define BEACON_TX_DBM 14            // below maximum: no bulk capacitor on 3V3
#endif
#ifndef BEACON_LED_PIN
#define BEACON_LED_PIN 2            // onboard LED
#endif
#ifndef BEACON_LED_ON
  #ifdef ESP8266
    #define BEACON_LED_ON LOW
  #else
    #define BEACON_LED_ON HIGH
  #endif
#endif
#define BEACON_BUTTON_PIN 0         // BOOT (ESP32) / FLASH (NodeMCU) button
#define BEACON_ERASE_HOLD_MS  3000UL

#define BEACON_REBROADCAST_MS 3000UL
#define BEACON_JITTER_MS      250   // de-sync the beacons
#define BEACON_DEDUP_MS       60000UL
#define BEACON_STATS_MS       30000UL
#define BEACON_TX_QUIET_MS    5     // UART idle after a send (see experiments/esp8266-mesh-test)
