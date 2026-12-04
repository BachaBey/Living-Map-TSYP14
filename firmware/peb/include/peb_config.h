// PEB configuration. Every value can be overridden with -D in platformio.ini.
#pragma once

// ---- Radio ----------------------------------------------------------------
#ifndef PEB_WIFI_CHANNEL
#define PEB_WIFI_CHANNEL 1          // must match the beacons and the robots
#endif

// ---- Cable between the two halves (UART2 on both) -------------------------
#ifndef PEB_CABLE_RX_PIN
#define PEB_CABLE_RX_PIN 16
#endif
#ifndef PEB_CABLE_TX_PIN
#define PEB_CABLE_TX_PIN 17
#endif
#ifndef PEB_CABLE_BAUD
#define PEB_CABLE_BAUD 115200
#endif
#define PEB_CABLE_KEEPALIVE_MS 5000UL   // Inside -> Outside, empty packet
#define PEB_CABLE_SILENT_MS    15000UL  // Outside reports Inside as silent

// ---- Mesh behaviour (docs/protocol/frame-format.md) -----------------------
#define PEB_DEDUP_EXPIRY_MS   60000UL   // relay rule 2: forget after 60 s
#define PEB_SILENT_BEACON_MS  180000UL  // no copy for 3 min = beacon lost
#define PEB_LOW_BATT_HOLD_MS  120000UL  // low-battery flag clears 2 min after the last report

// ---- Briefing (PEB-Inside) ------------------------------------------------
#define PEB_BRIEF_REPEATS     3         // the whole brief is sent this many times
#define PEB_BRIEF_REPEAT_MS   1000UL
#define PEB_BRIEF_GAP_MS      20UL      // between two frames of one brief
#define PEB_BRIEF_EXPIRY_MS   600000UL  // drop a pending brief after 10 min

// ---- Down path (PEB-Outside) ----------------------------------------------
#define PEB_GO_REPEATS        3         // GO_TRIGGER broadcast to robots outside
#define PEB_GO_REPEAT_MS      100UL

// ---- Uplink (PEB-Outside) -------------------------------------------------
#ifndef PEB_ENTRANCE
#define PEB_ENTRANCE "e1"           // topic livingmap/<entrance>/...
#endif
#ifndef PEB_MQTT_HOST
#define PEB_MQTT_HOST "broker.hivemq.com"
#endif
#ifndef PEB_MQTT_PORT
#define PEB_MQTT_PORT 1883
#endif
#define PEB_GPS_PERIOD_MS 30000UL

// Cellular modem (UART1). Pins match a bare SIM800L/SIM808 module; a TTGO
// T-Call uses RX 26, TX 27 and also needs PEB_MODEM_PWRKEY_PIN etc.
#ifndef PEB_MODEM_RX_PIN
#define PEB_MODEM_RX_PIN 26
#endif
#ifndef PEB_MODEM_TX_PIN
#define PEB_MODEM_TX_PIN 27
#endif
#ifndef PEB_MODEM_BAUD
#define PEB_MODEM_BAUD 115200
#endif
#ifndef PEB_APN
#define PEB_APN "internet"          // set to your SIM's APN
#endif
#ifndef PEB_APN_USER
#define PEB_APN_USER ""
#endif
#ifndef PEB_APN_PASS
#define PEB_APN_PASS ""
#endif

// Wi-Fi uplink (env outside_wifi): a phone hotspot instead of a modem.
#ifndef PEB_WIFI_SSID
#define PEB_WIFI_SSID "livingmap"
#endif
#ifndef PEB_WIFI_PASS
#define PEB_WIFI_PASS ""
#endif
