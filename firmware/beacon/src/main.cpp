// Living Map — droppable beacon (ESP32 and ESP8266).
// Empty: silent, waits for a frame addressed to its MAC. Loaded: broadcasts
// its frame every 3 s and relays the mesh. No battery reading in this build.
#include <Arduino.h>
#include <atomic>
#include "beacon_config.h"
#include "beacon_core.h"
#include "platform.h"

static beacon::Core core(BEACON_DEDUP_MS);
static uint8_t mac[6];
static uint32_t nextTx, nextStats, ledOffAt;
static struct { uint32_t own, relayed, dup, expired, bad, sendFail; } stats;

// ---- Receive queue: one producer (Wi-Fi), one consumer (loop) --------------
struct RxSlot { uint8_t len; uint8_t data[lm::MAX_FRAME]; };
static const uint8_t RXQ = 12;
static RxSlot rxq[RXQ];
static std::atomic<uint8_t> rxHead{0}, rxTail{0};
static std::atomic<uint32_t> rxOverflow{0};

static void onRecv(const uint8_t *d, int n) {
  if (n <= 0 || n > lm::MAX_FRAME) return;
  uint8_t h = rxHead.load(std::memory_order_relaxed), next = (h + 1) % RXQ;
  if (next == rxTail.load(std::memory_order_acquire)) {
    rxOverflow.store(rxOverflow.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    return;
  }
  memcpy(rxq[h].data, d, n);
  rxq[h].len = n;
  rxHead.store(next, std::memory_order_release);
}

// ---- Output ---------------------------------------------------------------
static void led(bool on) { digitalWrite(BEACON_LED_PIN, on ? BEACON_LED_ON : !BEACON_LED_ON); }

static void send(const uint8_t *d, uint8_t n) {
  Serial.flush();
  if (!platform::radioSend(d, n)) stats.sendFail++;
  delay(BEACON_TX_QUIET_MS);
}

static void printState() {
  Serial.printf("READY beacon mac=%02x:%02x:%02x:%02x:%02x:%02x channel=%u ",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], BEACON_CHANNEL);
  if (core.loaded())
    Serial.printf("LOADED origin=0x%02x msg_id=0x%04x len=%u\n", lm::originId(core.frame()),
                  lm::msgId(core.frame()), core.length());
  else
    Serial.println("EMPTY");
}

// ---- Loading --------------------------------------------------------------
static beacon::LoadStatus load(const uint8_t *f, uint16_t len) {
  beacon::LoadStatus st = core.check(f, len);
  if (st != beacon::LOAD_OK || core.loaded()) return st;
  if (!platform::storeSave(f, len)) return beacon::LOAD_STORAGE;
  core.set(f, len);
  nextTx = millis() + random(BEACON_JITTER_MS);
  return st;
}

static void erase() {
  if (!platform::storeErase()) { Serial.println("ERR erase failed"); return; }
  Serial.println("ERASED, restarting");
  Serial.flush();
  // GPIO0 low at reset enters the bootloader: wait for the button.
  while (digitalRead(BEACON_BUTTON_PIN) == LOW) delay(10);
  delay(50);
  ESP.restart();
}

// ---- Radio ----------------------------------------------------------------
static void handlePacket(uint8_t *d, uint8_t n) {
  if (d[0] == beacon::PT_LOAD_ACK) return;
  if (d[0] == beacon::PT_LOAD) {
    const uint8_t *f;
    uint16_t len;
    if (!beacon::Core::parseLoad(d, n, mac, f, len)) return;  // corrupt or not for us
    beacon::LoadStatus st = load(f, len);
    uint8_t id[3] = {0, 0, 0}, ack[beacon::LOAD_ACK_LEN];
    if (len >= 4) memcpy(id, f + lm::OFF_ORIGIN, 3);
    beacon::Core::buildAck(ack, mac, st, id);
    send(ack, sizeof ack);
    Serial.printf("LOAD radio status=%u\n", st);
    return;
  }
  switch (core.handle(d, n, millis())) {
    case beacon::RELAY:
      send(d, n);
      stats.relayed++;
      Serial.printf("RELAY type=0x%02x origin=0x%02x msg_id=0x%04x ttl=%u\n", lm::frameType(d),
                    lm::originId(d), lm::msgId(d), lm::ttl(d));
      break;
    case beacon::DUP:     stats.dup++; break;
    case beacon::EXPIRED: stats.expired++; break;
    case beacon::BAD:     stats.bad++; break;
    case beacon::SILENT:  break;
  }
}

// ---- Serial: "LOAD <hex>", "ERASE", "ID" ----------------------------------
static int nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static void handleLine(const char *s) {
  if (!strcmp(s, "ID")) return printState();
  if (!strcmp(s, "ERASE")) return erase();
  if (!strncmp(s, "LOAD ", 5)) {
    static uint8_t f[lm::MAX_FRAME];
    uint16_t n = 0;
    for (s += 5; *s; s += 2) {
      int hi = nibble(s[0]), lo = hi < 0 ? -1 : nibble(s[1]);
      if (lo < 0 || n == lm::MAX_FRAME) { Serial.println("ERR bad hex"); return; }
      f[n++] = hi << 4 | lo;
    }
    Serial.printf("LOAD serial status=%u\n", load(f, n));
    return printState();
  }
  if (*s) Serial.println("ERR unknown command (LOAD <hex> | ERASE | ID)");
}

static void serviceSerial() {
  static char line[520];
  static uint16_t n = 0;
  static bool tooLong = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (n < sizeof line - 1) line[n++] = c; else tooLong = true;
      continue;
    }
    line[n] = 0;
    if (tooLong) Serial.println("ERR line too long"); else handleLine(line);
    n = 0;
    tooLong = false;
  }
}

static void serviceButton(uint32_t now) {
  static uint32_t downAt = 0;
  static bool down = false;
  bool pressed = digitalRead(BEACON_BUTTON_PIN) == LOW;
  if (pressed && !down) downAt = now;
  down = pressed;
  if (down && now - downAt >= BEACON_ERASE_HOLD_MS) { led(true); erase(); }
}

// ---- Setup / loop ---------------------------------------------------------
void setup() {
  Serial.setRxBufferSize(1024);  // before begin(): a full LOAD line is ~500 bytes
  Serial.begin(115200);
  delay(200);
  Serial.println();
  pinMode(BEACON_LED_PIN, OUTPUT);
  pinMode(BEACON_BUTTON_PIN, INPUT_PULLUP);
  led(false);

  static uint8_t f[lm::MAX_FRAME];
  uint8_t n = platform::storeLoad(f);
  if (n && !core.set(f, n)) Serial.println("ERR stored frame invalid, ignored");

  if (!platform::radioBegin(BEACON_CHANNEL, BEACON_TX_DBM, onRecv)) {
    Serial.println("FATAL radio init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  platform::macAddress(mac);
  randomSeed(micros() ^ (uint32_t(mac[3]) << 16 | uint32_t(mac[4]) << 8 | mac[5]));
  nextTx = millis() + random(BEACON_JITTER_MS);
  nextStats = millis() + BEACON_STATS_MS;
  printState();
}

void loop() {
  uint8_t t = rxTail.load(std::memory_order_relaxed);
  while (t != rxHead.load(std::memory_order_acquire)) {
    handlePacket(rxq[t].data, rxq[t].len);
    t = (t + 1) % RXQ;
    rxTail.store(t, std::memory_order_release);
  }
  serviceSerial();
  uint32_t now = millis();
  serviceButton(now);

  if (int32_t(now - nextTx) >= 0) {
    led(true);  // loaded: short flash every 3 s; empty: long flash, no radio
    ledOffAt = now + (core.loaded() ? 40 : 600);
    if (core.loaded()) { send(core.frame(), core.length()); stats.own++; }
    nextTx = now + BEACON_REBROADCAST_MS + random(BEACON_JITTER_MS);
  }
  if (ledOffAt && int32_t(now - ledOffAt) >= 0) { led(false); ledOffAt = 0; }

  if (int32_t(now - nextStats) >= 0) {
    Serial.printf("STAT own_tx=%lu relayed=%lu dup=%lu ttl_drop=%lu bad=%lu send_fail=%lu rx_overflow=%lu heap=%lu up=%lus\n",
                  (unsigned long)stats.own, (unsigned long)stats.relayed, (unsigned long)stats.dup,
                  (unsigned long)stats.expired, (unsigned long)stats.bad, (unsigned long)stats.sendFail,
                  (unsigned long)rxOverflow.load(), (unsigned long)ESP.getFreeHeap(), (unsigned long)(now / 1000));
    nextStats = now + BEACON_STATS_MS;
  }
  delay(1);
}
