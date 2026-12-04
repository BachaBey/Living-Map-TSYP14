// Living Map — PEB-Inside.
//
// A mesh beacon just past the entrance, wired to PEB-Outside:
//   - relays mesh frames like any beacon (dedup with 60 s expiry, TTL);
//   - sends every new frame up the cable (once per expiry period, so the
//     Command Post hears every beacon about once a minute);
//   - stores every EVENT_BEACON frame and the low-battery reports;
//   - on a GO_TRIGGER from the cable: floods it into the mesh, then briefs
//     the target robot the first time it hears that robot, by replaying the
//     stored frames of its mission (ttl = 1, so the brief stays local).

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <lm_frame.h>
#include "peb_config.h"
#include "cable_link.h"
#include <lm_dedup.h>
#include "frame_store.h"

static HardwareSerial &Cable = Serial2;
static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static lm::DedupCache<512> dedup(PEB_DEDUP_EXPIRY_MS);  // live-map traffic too
static peb::FrameStore<128> store;
static peb::CableParser cable;

// ---- ESP-NOW receive queue (callback runs in the Wi-Fi task) -------------
struct RxSlot { uint8_t len; uint8_t data[lm::MAX_FRAME]; };
static const uint8_t RXQ = 16;
static RxSlot rxq[RXQ];
static volatile uint8_t rxHead = 0, rxTail = 0;
static volatile uint32_t rxOverflow = 0;

static void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  uint8_t next = (rxHead + 1) % RXQ;
  if (next == rxTail || len <= 0 || len > lm::MAX_FRAME) { rxOverflow++; return; }
  memcpy(rxq[rxHead].data, data, len);
  rxq[rxHead].len = len;
  rxHead = next;
}

// ---- Pending briefs -------------------------------------------------------
struct Brief {
  bool active;
  uint8_t target;
  uint8_t mission;
  uint32_t createdAt;
  uint8_t sent;        // repeats done; 0 = waiting to hear the target
  uint32_t lastSentAt;
};
static Brief briefs[4];

struct Stats { uint32_t rx, bad, dup, relayed, up, stored, full, briefs; } stats;

// ---- Output ---------------------------------------------------------------
static void radioSend(const uint8_t *f, uint8_t len) {
  esp_now_send(BROADCAST, f, len);
}

static void cableSend(const uint8_t *f, uint8_t len) {
  uint8_t pkt[lm::MAX_FRAME + 2];
  uint16_t n = peb::cableEncode(f, len, pkt);
  Cable.write(pkt, n);
}

static void sendBrief(Brief &b, uint32_t now) {
  static uint16_t idx[128];
  uint16_t n = store.buildBrief(b.mission, now, idx, 128, PEB_SILENT_BEACON_MS,
                                PEB_LOW_BATT_HOLD_MS);
  for (uint16_t i = 0; i < n; i++) {
    const peb::StoredFrame &s = store.at(idx[i]);
    uint8_t f[lm::MAX_FRAME];
    memcpy(f, s.data, s.len);
    f[lm::OFF_TTL] = 1;  // receivers take it to 0 and don't relay
    lm::seal(f, s.len);
    radioSend(f, s.len);
    delay(PEB_BRIEF_GAP_MS);
  }
  b.sent++;
  b.lastSentAt = now;
  if (b.sent == 1) {
    stats.briefs++;
    Serial.printf("BRIEF target=0x%02x mission=0x%02x frames=%u\n", b.target, b.mission, n);
  }
  if (b.sent >= PEB_BRIEF_REPEATS) b.active = false;
}

static void queueBrief(uint8_t target, uint8_t mission, uint32_t now) {
  if (mission == lm::MISSION_EXPLORE) return;  // nothing to replay
  Brief *slot = &briefs[0];
  for (Brief &b : briefs) {
    if (b.active && b.target == target) { slot = &b; break; }  // newer order wins
    if (!b.active) slot = &b;
  }
  *slot = Brief{true, target, mission, now, 0, 0};
  // "all robots": nobody to wait for, brief right away
  if (target == lm::ID_ALL_ROBOTS) slot->lastSentAt = now - PEB_BRIEF_REPEAT_MS;
}

// Called for every valid frame heard from the mesh, duplicate or not.
static void onHeardFrom(uint8_t origin, uint32_t now) {
  for (Brief &b : briefs) {
    if (b.active && b.sent == 0 && b.target == origin) sendBrief(b, now);
  }
}

static void serviceBriefs(uint32_t now) {
  for (Brief &b : briefs) {
    if (!b.active) continue;
    if (b.sent == 0 && b.target != lm::ID_ALL_ROBOTS) {
      if (now - b.createdAt > PEB_BRIEF_EXPIRY_MS) b.active = false;
      continue;
    }
    if (now - b.lastSentAt >= PEB_BRIEF_REPEAT_MS) sendBrief(b, now);
  }
}

// ---- Frame handling -------------------------------------------------------
static void handleMeshFrame(uint8_t *f, uint8_t len, uint32_t now) {
  stats.rx++;
  if (!lm::isValidFrame(f, len) || f[lm::OFF_TYPE] == lm::FT_ACK) { stats.bad++; return; }

  // Bookkeeping on every copy, so a beacon's 3 s rebroadcast keeps it alive.
  if (store.put(f, len, now) == store.FULL) stats.full++;
  if (f[lm::OFF_TYPE] == lm::FT_STATUS_UPDATE &&
      f[lm::OFF_STATUS_CODE] == lm::ST_BEACON_LOW_BATTERY) {
    store.markLowBattery(lm::originId(f), lm::msgId(f), now);
  }
  onHeardFrom(lm::originId(f), now);

  if (dedup.checkAndInsert(lm::frameKey(f), now)) { stats.dup++; return; }

  if (f[lm::OFF_TYPE] == lm::FT_EVENT_BEACON) stats.stored = store.count();

  // Up the cable: everything new except orders on their way down.
  if (lm::originId(f) != lm::ID_COMMAND_POST) {
    cableSend(f, len);
    stats.up++;
  }

  // Relay like a beacon.
  if (f[lm::OFF_TTL] > 0) f[lm::OFF_TTL]--;
  if (f[lm::OFF_TTL] > 0) {
    lm::seal(f, len);
    radioSend(f, len);
    stats.relayed++;
  }
}

static void handleCableFrame(const uint8_t *f, uint8_t len, uint32_t now) {
  if (f[lm::OFF_TYPE] != lm::FT_GO_TRIGGER) return;  // only orders come down
  if (dedup.checkAndInsert(lm::frameKey(f), now)) return;
  uint8_t target = f[lm::OFF_TARGET_ID], mission = f[lm::OFF_MISSION_CODE];
  Serial.printf("GO target=0x%02x mission=0x%02x\n", target, mission);
  if (f[lm::OFF_TTL] > 0) radioSend(f, len);  // robots already inside hear it too
  queueBrief(target, mission, now);
}

// ---- Setup / loop ---------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Cable.setRxBufferSize(2048);
  Cable.begin(PEB_CABLE_BAUD, SERIAL_8N1, PEB_CABLE_RX_PIN, PEB_CABLE_TX_PIN);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(PEB_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("FATAL esp_now_init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = PEB_WIFI_CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);

  Serial.printf("READY peb-inside mac=%s channel=%u store=%u\n",
                WiFi.macAddress().c_str(), PEB_WIFI_CHANNEL, store.capacity());
}

void loop() {
  uint32_t now = millis();

  while (rxTail != rxHead) {
    handleMeshFrame(rxq[rxTail].data, rxq[rxTail].len, now);
    rxTail = (rxTail + 1) % RXQ;
  }

  while (Cable.available()) {
    if (cable.feed(Cable.read(), now) == peb::CableParser::FRAME) {
      handleCableFrame(cable.frame(), cable.length(), now);
    }
  }

  serviceBriefs(now);

  static uint32_t lastKeepalive = 0;
  if (now - lastKeepalive >= PEB_CABLE_KEEPALIVE_MS) {
    lastKeepalive = now;
    cableSend(nullptr, 0);
  }

  static uint32_t lastStat = 0;
  if (now - lastStat >= 30000) {
    lastStat = now;
    Serial.printf("STAT rx=%lu bad=%lu dup=%lu relayed=%lu up=%lu stored=%u/%u full=%lu briefs=%lu rx_overflow=%lu\n",
                  (unsigned long)stats.rx, (unsigned long)stats.bad, (unsigned long)stats.dup,
                  (unsigned long)stats.relayed, (unsigned long)stats.up, store.count(),
                  store.capacity(), (unsigned long)stats.full, (unsigned long)stats.briefs,
                  (unsigned long)rxOverflow);
  }
}
