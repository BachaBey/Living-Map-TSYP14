// PEB-Inside's store of EVENT_BEACON frames, and the mission brief built
// from it. Pure logic: no Arduino calls, time is passed in.
//
// One copy per (origin_id, msg_id), however many times it arrives. Each
// entry remembers when it was last heard (any copy, including the beacons'
// 3 s rebroadcasts) and when its beacon last reported a low battery, so the
// repair brief can be built here without asking the Command Post.
#pragma once

#include <stdint.h>
#include <string.h>
#include <lm_frame.h>

namespace peb {

struct StoredFrame {
  bool used;
  uint8_t len;
  uint8_t data[lm::MAX_FRAME];
  uint32_t lastHeard;
  uint32_t lowBattAt;
  bool lowBatt;

  uint8_t origin() const { return data[lm::OFF_ORIGIN]; }
  uint16_t msgId() const { return lm::msgId(data); }
  uint8_t seq() const { return data[lm::OFF_SEQ_NUM]; }
  uint8_t eventType() const { return data[lm::OFF_EVENT_TYPE]; }
};

template <uint16_t N>
class FrameStore {
 public:
  enum PutResult { ADDED, REFRESHED, FULL, IGNORED };

  // Store or refresh an EVENT_BEACON frame. Other types are ignored.
  PutResult put(const uint8_t *f, uint8_t len, uint32_t now) {
    if (len == 0 || f[lm::OFF_TYPE] != lm::FT_EVENT_BEACON) return IGNORED;
    int i = find(f[lm::OFF_ORIGIN], lm::msgId(f));
    if (i >= 0) {
      slots_[i].lastHeard = now;
      return REFRESHED;
    }
    for (uint16_t j = 0; j < N; j++) {
      if (slots_[j].used) continue;
      StoredFrame &s = slots_[j];
      s.used = true;
      s.len = len;
      memcpy(s.data, f, len);
      s.lastHeard = now;
      s.lowBatt = false;
      s.lowBattAt = 0;
      count_++;
      return ADDED;
    }
    return FULL;
  }

  // A beacon's STATUS_UPDATE names it by its stored frame's identifier.
  bool markLowBattery(uint8_t origin, uint16_t msgId, uint32_t now) {
    int i = find(origin, msgId);
    if (i < 0) return false;
    slots_[i].lowBatt = true;
    slots_[i].lowBattAt = now;
    return true;
  }

  bool needsRepair(const StoredFrame &s, uint32_t now, uint32_t silentMs,
                   uint32_t lowBattHoldMs) const {
    bool low = s.lowBatt && now - s.lowBattAt < lowBattHoldMs;
    return low || now - s.lastHeard >= silentMs;
  }

  // Fills `out` with slot indices to replay, in drop order (by origin, then
  // seq_num). Returns how many.
  //  - mission 0x01-0x05: every frame of that event_type, plus the chain of
  //    beacons of the same Writer that leads to it (seq 1..k), because each
  //    frame's path starts at the previous beacon.
  //  - mission 0x80 (repair): the frames of beacons that reported a low
  //    battery or went silent, so the Writer can load exact copies.
  //  - anything else (explore): nothing.
  uint16_t buildBrief(uint8_t mission, uint32_t now, uint16_t *out,
                      uint16_t maxOut, uint32_t silentMs,
                      uint32_t lowBattHoldMs) const {
    bool pick[N] = {};
    if (mission >= lm::EV_GAS && mission <= lm::EV_ROBOT_DOWN) {
      for (uint16_t i = 0; i < N; i++) {
        if (slots_[i].used && slots_[i].eventType() == mission) addChain(i, pick);
      }
    } else if (mission == lm::MISSION_REPAIR) {
      for (uint16_t i = 0; i < N; i++) {
        if (slots_[i].used && needsRepair(slots_[i], now, silentMs, lowBattHoldMs)) pick[i] = true;
      }
    }

    uint16_t n = 0;
    for (uint16_t i = 0; i < N && n < maxOut; i++) {
      if (pick[i]) out[n++] = i;
    }
    // insertion sort by (origin, msg_id): msg_id grows with drop order and,
    // unlike seq_num, does not restart when a Writer starts a new run
    for (uint16_t a = 1; a < n; a++) {
      uint16_t v = out[a];
      int b = a - 1;
      while (b >= 0 && before(slots_[v], slots_[out[b]])) { out[b + 1] = out[b]; b--; }
      out[b + 1] = v;
    }
    return n;
  }

  const StoredFrame &at(uint16_t i) const { return slots_[i]; }
  uint16_t count() const { return count_; }
  static constexpr uint16_t capacity() { return N; }

 private:
  int find(uint8_t origin, uint16_t msgId) const {
    for (uint16_t i = 0; i < N; i++) {
      if (slots_[i].used && slots_[i].origin() == origin && slots_[i].msgId() == msgId) return i;
    }
    return -1;
  }

  static bool before(const StoredFrame &x, const StoredFrame &y) {
    if (x.origin() != y.origin()) return x.origin() < y.origin();
    return x.msgId() < y.msgId();
  }

  // Mark slot t and, walking back seq k-1 .. 1, the frame of the same origin
  // with that seq and the largest msg_id below the one after it. This picks
  // the right run when a Writer has dropped beacons in several runs.
  void addChain(uint16_t t, bool *pick) const {
    pick[t] = true;
    uint8_t origin = slots_[t].origin();
    uint16_t nextMsg = slots_[t].msgId();
    for (int seq = int(slots_[t].seq()) - 1; seq >= 1; seq--) {
      int best = -1;
      for (uint16_t i = 0; i < N; i++) {
        const StoredFrame &s = slots_[i];
        if (!s.used || s.origin() != origin || s.seq() != seq || s.msgId() >= nextMsg) continue;
        if (best < 0 || s.msgId() > slots_[best].msgId()) best = i;
      }
      if (best < 0) break;  // missing link: the brief stops at the gap
      pick[best] = true;
      nextMsg = slots_[best].msgId();
    }
  }

  StoredFrame slots_[N] = {};
  uint16_t count_ = 0;
};

}  // namespace peb
