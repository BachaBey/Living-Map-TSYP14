// Living Map — PEB-Outside.
//
// Converts between the cable to PEB-Inside, ESP-NOW (robots waiting
// outside) and the uplink to the MQTT broker:
//   up    cable frame          -> publish livingmap/<entrance>/up (raw bytes)
//   down  livingmap/<e>/down   -> GO_TRIGGER only: broadcast to the robots
//                                 outside and send down the cable
//   gps   livingmap/<e>/gps    -> "lat,lon" every 30 s, retained
//   status livingmap/<e>/status -> "online" / "offline" (MQTT last will),
//                                 "inside-silent" when the cable goes quiet
//
// Uplink, chosen at build time (see platformio.ini):
//   - a cellular modem through TinyGSM: SIM800L / SIM808 (2G GPRS) or
//     SIM7600 / A7670 (4G); GNSS when the modem has it;
//   - PEB_UPLINK_WIFI: a phone hotspot (bench and demo fallback).
//
// The modem's blocking calls run in their own FreeRTOS task, so a slow
// reconnect never stops loop() from draining the cable.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <lm_frame.h>
#include "peb_config.h"
#include "cable_link.h"
#include <lm_dedup.h>

#ifdef PEB_UPLINK_WIFI
  #include <WiFiClient.h>
  static WiFiClient net;
#else
  #define TINY_GSM_RX_BUFFER 1024
  #include <TinyGsmClient.h>
  static HardwareSerial &SerialAT = Serial1;
  static TinyGsm modem(SerialAT);
  static TinyGsmClient net(modem);
#endif
#include <PubSubClient.h>

static HardwareSerial &Cable = Serial2;
static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static PubSubClient mqtt(net);
static peb::CableParser cable;
static lm::DedupCache<32> downDedup(PEB_DEDUP_EXPIRY_MS);

static const String T_BASE   = String("livingmap/") + PEB_ENTRANCE;
static const String T_UP     = T_BASE + "/up";
static const String T_DOWN   = T_BASE + "/down";
static const String T_GPS    = T_BASE + "/gps";
static const String T_STATUS = T_BASE + "/status";

struct Pkt { uint8_t len; uint8_t data[lm::MAX_FRAME]; };
static QueueHandle_t upQ;    // loop() -> uplink task
static QueueHandle_t downQ;  // uplink task -> loop()
static volatile bool insideSilent = false, insideSilentChanged = false;

// ---- Uplink task ----------------------------------------------------------
static void onMqtt(char *topic, byte *payload, unsigned int len) {
  if (T_DOWN != topic) return;
  if (len == 0 || len > lm::MAX_FRAME) return;
  Pkt p;
  p.len = len;
  memcpy(p.data, payload, len);
  xQueueSend(downQ, &p, 0);
}

static bool linkUp() {
#ifdef PEB_UPLINK_WIFI
  if (WiFi.status() == WL_CONNECTED) return true;
  Serial.println("UPLINK wifi connecting");
  WiFi.begin(PEB_WIFI_SSID, PEB_WIFI_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) vTaskDelay(pdMS_TO_TICKS(250));
  return WiFi.status() == WL_CONNECTED;
#else
  if (modem.isGprsConnected()) return true;
  Serial.println("UPLINK modem: waiting for network");
  if (!modem.waitForNetwork(60000L)) { Serial.println("UPLINK no network"); return false; }
  if (!modem.gprsConnect(PEB_APN, PEB_APN_USER, PEB_APN_PASS)) {
    Serial.println("UPLINK data connection failed");
    return false;
  }
  Serial.println("UPLINK data connected");
  return true;
#endif
}

static bool mqttUp() {
  if (mqtt.connected()) return true;
  String id = String("peb-") + PEB_ENTRANCE + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  // last will: the broker tells the Command Post the moment we drop off
  if (!mqtt.connect(id.c_str(), T_STATUS.c_str(), 1, true, "offline")) {
    Serial.printf("MQTT connect failed rc=%d\n", mqtt.state());
    return false;
  }
  mqtt.publish(T_STATUS.c_str(), "online", true);
  mqtt.subscribe(T_DOWN.c_str(), 1);
  Serial.println("MQTT connected");
  return true;
}

static void publishGps() {
#if defined(TINY_GSM_MODEM_HAS_GPS) && !defined(PEB_UPLINK_WIFI)
  float lat = 0, lon = 0;
  if (modem.getGPS(&lat, &lon)) {
    char buf[40];
    snprintf(buf, sizeof(buf), "%.6f,%.6f", lat, lon);
    mqtt.publish(T_GPS.c_str(), buf, true);
  }
#elif defined(PEB_FIXED_LAT) && defined(PEB_FIXED_LON)
  // no GNSS on this uplink: position measured by hand when installing
  mqtt.publish(T_GPS.c_str(), PEB_FIXED_LAT "," PEB_FIXED_LON, true);
#endif
}

static void uplinkTask(void *) {
#ifndef PEB_UPLINK_WIFI
  SerialAT.begin(PEB_MODEM_BAUD, SERIAL_8N1, PEB_MODEM_RX_PIN, PEB_MODEM_TX_PIN);
  vTaskDelay(pdMS_TO_TICKS(3000));  // modem boot
  Serial.println("UPLINK modem init");
  modem.restart();
  Serial.printf("UPLINK modem: %s\n", modem.getModemInfo().c_str());
  #ifdef TINY_GSM_MODEM_HAS_GPS
  modem.enableGPS();
  #endif
#endif
  mqtt.setServer(PEB_MQTT_HOST, PEB_MQTT_PORT);
  mqtt.setBufferSize(512);  // a 250 B frame + topic does not fit the default 256
  mqtt.setKeepAlive(30);
  mqtt.setCallback(onMqtt);

  uint32_t lastGps = 0, backoff = 1000;
  for (;;) {
    if (!linkUp() || !mqttUp()) {
      vTaskDelay(pdMS_TO_TICKS(backoff));
      backoff = min<uint32_t>(backoff * 2, 30000);
      continue;
    }
    backoff = 1000;
    mqtt.loop();

    Pkt p;
    while (xQueuePeek(upQ, &p, 0) == pdTRUE) {
      if (!mqtt.publish(T_UP.c_str(), p.data, p.len)) break;  // keep it for the retry
      xQueueReceive(upQ, &p, 0);
    }
    if (insideSilentChanged) {
      insideSilentChanged = false;
      mqtt.publish(T_STATUS.c_str(), insideSilent ? "inside-silent" : "online", true);
    }
    if (millis() - lastGps >= PEB_GPS_PERIOD_MS || lastGps == 0) {
      lastGps = millis() | 1;
      publishGps();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---- Cable and radio (loop) ----------------------------------------------
static void cableSend(const uint8_t *f, uint8_t len) {
  uint8_t pkt[lm::MAX_FRAME + 2];
  Cable.write(pkt, peb::cableEncode(f, len, pkt));
}

static void handleDown(Pkt &p, uint32_t now) {
  // only orders from the Command Post go down
  if (!lm::isValidFrame(p.data, p.len) || p.data[lm::OFF_TYPE] != lm::FT_GO_TRIGGER ||
      lm::originId(p.data) != lm::ID_COMMAND_POST) {
    Serial.println("DOWN rejected (not a valid GO_TRIGGER from the Command Post)");
    return;
  }
  if (downDedup.checkAndInsert(lm::frameKey(p.data), now)) return;
  Serial.printf("GO target=0x%02x mission=0x%02x\n", p.data[lm::OFF_TARGET_ID],
                p.data[lm::OFF_MISSION_CODE]);
  cableSend(p.data, p.len);  // PEB-Inside floods it and prepares the brief
  for (int i = 0; i < PEB_GO_REPEATS; i++) {  // robots dedup the repeats
    esp_now_send(BROADCAST, p.data, p.len);
    delay(PEB_GO_REPEAT_MS);
  }
}

static void upEnqueue(const uint8_t *f, uint8_t len) {
  Pkt p;
  p.len = len;
  memcpy(p.data, f, len);
  if (xQueueSend(upQ, &p, 0) != pdTRUE) {  // full: drop the oldest, beacons re-flood anyway
    Pkt old;
    xQueueReceive(upQ, &old, 0);
    xQueueSend(upQ, &p, 0);
  }
}

void setup() {
  Serial.begin(115200);
  Cable.setRxBufferSize(4096);
  Cable.begin(PEB_CABLE_BAUD, SERIAL_8N1, PEB_CABLE_RX_PIN, PEB_CABLE_TX_PIN);

  upQ = xQueueCreate(48, sizeof(Pkt));
  downQ = xQueueCreate(4, sizeof(Pkt));

  WiFi.mode(WIFI_STA);
#ifdef PEB_UPLINK_WIFI
  // ESP-NOW must share the hotspot's channel; robots must use it too.
  WiFi.begin(PEB_WIFI_SSID, PEB_WIFI_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  uint8_t channel = WiFi.channel();
  Serial.printf("WIFI channel=%u (robots and beacons must use it)\n", channel);
#else
  WiFi.disconnect();
  esp_wifi_set_channel(PEB_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  uint8_t channel = PEB_WIFI_CHANNEL;
#endif
  if (esp_now_init() != ESP_OK) {
    Serial.println("FATAL esp_now_init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = 0;  // current channel
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  xTaskCreatePinnedToCore(uplinkTask, "uplink", 8192, nullptr, 1, nullptr, 0);
  Serial.printf("READY peb-outside mac=%s channel=%u entrance=%s\n",
                WiFi.macAddress().c_str(), channel, PEB_ENTRANCE);
}

void loop() {
  uint32_t now = millis();
  static uint32_t lastCableByte = 0;

  while (Cable.available()) {
    lastCableByte = now;
    if (cable.feed(Cable.read(), now) == peb::CableParser::FRAME) {
      upEnqueue(cable.frame(), cable.length());
    }
  }

  bool silent = now - lastCableByte > PEB_CABLE_SILENT_MS;
  if (silent != insideSilent) {
    insideSilent = silent;
    insideSilentChanged = true;
    Serial.println(silent ? "CABLE silent" : "CABLE back");
  }

  Pkt p;
  while (xQueueReceive(downQ, &p, 0) == pdTRUE) handleDown(p, now);

  delay(1);
}
