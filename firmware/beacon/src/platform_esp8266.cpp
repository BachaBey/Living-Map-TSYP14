#ifdef ESP8266
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <espnow.h>
extern "C" {
#include <user_interface.h>
}
#include <lm_frame.h>
#include "platform.h"

// EEPROM: 'B' '2' | length | frame. Differs from the v1 testbed's 'L' 'M'.
static const uint16_t EE_SIZE = 512;
static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static platform::RecvFn recvFn;
static void onRecv(uint8_t *, uint8_t *d, uint8_t n) { recvFn(d, n); }

namespace platform {

bool radioBegin(uint8_t channel, uint8_t dbm, RecvFn fn) {
  recvFn = fn;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setOutputPower(dbm);
  if (!wifi_set_channel(channel)) return false;
  if (esp_now_init() != 0) return false;
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
  return esp_now_add_peer(BROADCAST, ESP_NOW_ROLE_COMBO, channel, NULL, 0) == 0 &&
         esp_now_register_recv_cb(onRecv) == 0;
}

bool radioSend(const uint8_t *d, uint8_t n) {
  return esp_now_send(BROADCAST, const_cast<uint8_t *>(d), n) == 0;
}

void macAddress(uint8_t mac[6]) { WiFi.macAddress(mac); }

uint8_t storeLoad(uint8_t *buf) {
  EEPROM.begin(EE_SIZE);
  uint8_t n = 0;
  if (EEPROM.read(0) == 'B' && EEPROM.read(1) == '2') n = EEPROM.read(2);
  if (n > lm::MAX_FRAME) n = 0;
  for (uint8_t i = 0; i < n; i++) buf[i] = EEPROM.read(3 + i);
  EEPROM.end();
  return n;
}

bool storeSave(const uint8_t *d, uint8_t n) {
  EEPROM.begin(EE_SIZE);
  EEPROM.write(0, 'B');
  EEPROM.write(1, '2');
  EEPROM.write(2, n);
  for (uint8_t i = 0; i < n; i++) EEPROM.write(3 + i, d[i]);
  bool ok = EEPROM.end();  // commits, then frees the RAM copy
  static uint8_t back[lm::MAX_FRAME];
  return ok && storeLoad(back) == n && memcmp(back, d, n) == 0;
}

bool storeErase() {
  EEPROM.begin(EE_SIZE);
  EEPROM.write(0, 0);
  return EEPROM.end();
}

}  // namespace platform
#endif
