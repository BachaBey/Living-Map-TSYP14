// What differs between ESP32 and ESP8266: radio and flash storage.
#pragma once
#include <stdint.h>

namespace platform {
typedef void (*RecvFn)(const uint8_t *data, int len);  // runs in the Wi-Fi context
bool radioBegin(uint8_t channel, uint8_t dbm, RecvFn fn);
bool radioSend(const uint8_t *data, uint8_t len);      // broadcast
void macAddress(uint8_t mac[6]);

uint8_t storeLoad(uint8_t *buf);                       // length, 0 = empty
bool storeSave(const uint8_t *data, uint8_t len);      // verified by reading back
bool storeErase();
}  // namespace platform
