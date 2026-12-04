// Dedup cache with expiry (relay rule 2 of docs/protocol/frame-format.md).
// Keys are lm::frameKey(). Pure logic: time is passed in, wraps safely.
#pragma once

#include <stdint.h>

namespace lm {

template <uint16_t N>
class DedupCache {
 public:
  explicit DedupCache(uint32_t expiryMs) : expiryMs_(expiryMs) {}

  // True if `key` was seen less than expiryMs ago. Otherwise records it
  // (now) and returns false. A hit does not refresh the entry, so a frame
  // heard continuously is still let through once per expiry period.
  bool checkAndInsert(uint32_t key, uint32_t now) {
    uint16_t victim = 0;
    uint32_t oldestAge = 0;
    for (uint16_t i = 0; i < N; i++) {
      Entry &e = slots_[i];
      uint32_t age = now - e.seenAt;
      bool live = e.used && age < expiryMs_;
      if (live && e.key == key) return true;
      if (!live) { victim = i; oldestAge = UINT32_MAX; continue; }
      if (oldestAge != UINT32_MAX && age >= oldestAge) { victim = i; oldestAge = age; }
    }
    slots_[victim] = Entry{key, now, true};
    return false;
  }

 private:
  struct Entry { uint32_t key; uint32_t seenAt; bool used; };
  Entry slots_[N] = {};
  uint32_t expiryMs_;
};

}  // namespace lm
