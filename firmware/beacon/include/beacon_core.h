// Beacon decisions: loading and relaying. Pure logic, host-tested.
#pragma once

#include <stdint.h>
#include <string.h>
#include <lm_dedup.h>
#include <lm_frame.h>

namespace beacon {

// PROVISIONAL loading packets (not in docs/protocol/frame-format.md yet).
// Never relayed: other nodes reject these types as invalid frames.
//   LOAD      0x10 | beacon MAC (6) | complete EVENT_BEACON frame | checksum
//   LOAD_ACK  0x11 | beacon MAC (6) | status | origin_id | msg_id (2) | checksum
// The MAC is in the payload because the receive callbacks don't all say whether
// a packet was unicast; without it, an empty beacon would load mesh traffic.
const uint8_t PT_LOAD       = 0x10;
const uint8_t PT_LOAD_ACK   = 0x11;
const uint8_t LOAD_OVERHEAD = 8;
const uint8_t LOAD_ACK_LEN  = 12;

enum LoadStatus : uint8_t {
  LOAD_OK = 0,        // stored (or this exact frame was already stored)
  LOAD_BUSY = 1,      // holds another frame: erase first
  LOAD_INVALID = 2,   // not a valid EVENT_BEACON
  LOAD_STORAGE = 3,   // flash write failed
};

enum Verdict { RELAY, BAD, SILENT, DUP, EXPIRED };

class Core {
 public:
  explicit Core(uint32_t dedupMs) : dedup_(dedupMs) {}

  bool loaded() const { return len_ > 0; }
  const uint8_t *frame() const { return frame_; }
  uint8_t length() const { return len_; }

  static bool loadable(const uint8_t *f, uint16_t len) {
    return lm::isValidFrame(f, len) && f[lm::OFF_TYPE] == lm::FT_EVENT_BEACON;
  }

  LoadStatus check(const uint8_t *f, uint16_t len) const {
    if (!loadable(f, len)) return LOAD_INVALID;
    if (loaded() && (len != len_ || memcmp(f, frame_, len) != 0)) return LOAD_BUSY;
    return LOAD_OK;
  }

  bool set(const uint8_t *f, uint16_t len) {
    if (!loadable(f, len)) return false;
    memcpy(frame_, f, len);
    len_ = len;
    return true;
  }

  // True if this is an intact LOAD for `mac`; then (f, len) is the inner frame.
  static bool parseLoad(const uint8_t *p, uint16_t n, const uint8_t *mac,
                        const uint8_t *&f, uint16_t &len) {
    if (n <= LOAD_OVERHEAD || n > lm::MAX_FRAME || p[0] != PT_LOAD) return false;
    if (!lm::checksumOk(p, n) || memcmp(p + 1, mac, 6) != 0) return false;
    f = p + 7;
    len = n - LOAD_OVERHEAD;
    return true;
  }

  // `id` is the 3-byte (origin_id, msg_id) of the frame that was offered.
  static void buildAck(uint8_t *out, const uint8_t *mac, LoadStatus st, const uint8_t *id) {
    out[0] = PT_LOAD_ACK;
    memcpy(out + 1, mac, 6);
    out[7] = st;
    memcpy(out + 8, id, 3);
    lm::seal(out, LOAD_ACK_LEN);
  }

  // Relay rules of frame-format.md. On RELAY, `f` is updated, ready to send.
  Verdict handle(uint8_t *f, uint16_t len, uint32_t now) {
    if (!lm::isValidFrame(f, len) || f[lm::OFF_TYPE] == lm::FT_ACK) return BAD;
    if (!loaded()) return SILENT;
    uint32_t key = lm::frameKey(f);
    if (key == lm::frameKey(frame_)) return DUP;  // our own frame, echoed
    if (dedup_.checkAndInsert(key, now)) return DUP;
    if (f[lm::OFF_TTL] > 0) f[lm::OFF_TTL]--;
    if (f[lm::OFF_TTL] == 0) return EXPIRED;
    lm::seal(f, len);
    return RELAY;
  }

 private:
  uint8_t frame_[lm::MAX_FRAME] = {};
  uint8_t len_ = 0;
  lm::DedupCache<512> dedup_;  // room for ~60 s of live-map traffic (MAP_TILE/POSE)
};

}  // namespace beacon
