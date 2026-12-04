#ifdef ESP32
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <lm_frame.h>
#include "platform.h"

static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static platform::RecvFn recvFn;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void onRecv(const esp_now_recv_info_t *, const uint8_t *d, int n) { recvFn(d, n); }
#else
static void onRecv(const uint8_t *, const uint8_t *d, int n) { recvFn(d, n); }
#endif

namespace platform {

bool radioBegin(uint8_t channel, uint8_t dbm, RecvFn fn) {
  recvFn = fn;
  setCpuFrequencyMhz(80);  // less current, no bulk capacitor
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);    // modem sleep would miss frames
  if (esp_wifi_set_max_tx_power(dbm * 4) != ESP_OK) return false;
  if (esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  if (esp_now_init() != ESP_OK) return false;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = channel;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK && esp_now_register_recv_cb(onRecv) == ESP_OK;
}

bool radioSend(const uint8_t *d, uint8_t n) { return esp_now_send(BROADCAST, d, n) == ESP_OK; }

void macAddress(uint8_t mac[6]) { WiFi.macAddress(mac); }

uint8_t storeLoad(uint8_t *buf) {
  Preferences p;
  if (!p.begin("beacon", true)) return 0;
  size_t n = p.getBytesLength("frame");
  if (n > lm::MAX_FRAME || p.getBytes("frame", buf, n) != n) n = 0;
  p.end();
  return n;
}

bool storeSave(const uint8_t *d, uint8_t n) {
  Preferences p;
  if (!p.begin("beacon", false)) return false;
  bool ok = p.putBytes("frame", d, n) == n;
  p.end();
  static uint8_t back[lm::MAX_FRAME];
  return ok && storeLoad(back) == n && memcmp(back, d, n) == 0;
}

bool storeErase() {
  Preferences p;
  if (!p.begin("beacon", false)) return false;
  bool ok = p.clear();
  p.end();
  return ok;
}

}  // namespace platform
#endif
