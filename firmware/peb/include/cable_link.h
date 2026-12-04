// Framing on the cable between PEB-Inside and PEB-Outside.
//
//   0x7E | len | len bytes of a radio frame (unchanged)
//
// len = 0 is a keepalive and carries no frame. A received frame is checked
// with lm::isValidFrame, so a corrupted or misaligned packet is dropped and
// the parser waits for the next start byte. Pure logic: no Arduino calls.
#pragma once

#include <stdint.h>
#include <string.h>
#include <lm_frame.h>

namespace peb {

const uint8_t CABLE_START = 0x7E;
const uint32_t CABLE_BYTE_TIMEOUT_MS = 50;  // gap inside a packet = lost bytes

// Writes the packet for `frame` into out (len + 2 bytes). Returns its length.
inline uint16_t cableEncode(const uint8_t *frame, uint8_t len, uint8_t *out) {
  out[0] = CABLE_START;
  out[1] = len;
  if (len) memcpy(out + 2, frame, len);
  return uint16_t(len) + 2;
}

class CableParser {
 public:
  enum Result { NONE, FRAME, KEEPALIVE, BAD };

  // Feed one byte. On FRAME, frame()/length() hold a valid radio frame.
  Result feed(uint8_t b, uint32_t nowMs) {
    if (state_ != WAIT_START && nowMs - lastByteMs_ > CABLE_BYTE_TIMEOUT_MS) {
      state_ = WAIT_START;
    }
    lastByteMs_ = nowMs;

    switch (state_) {
      case WAIT_START:
        if (b == CABLE_START) state_ = WAIT_LEN;
        return NONE;
      case WAIT_LEN:
        if (b == 0) { state_ = WAIT_START; return KEEPALIVE; }
        if (b > lm::MAX_FRAME) { state_ = WAIT_START; return BAD; }
        want_ = b;
        got_ = 0;
        state_ = DATA;
        return NONE;
      case DATA:
        buf_[got_++] = b;
        if (got_ < want_) return NONE;
        state_ = WAIT_START;
        return lm::isValidFrame(buf_, want_) ? FRAME : BAD;
    }
    return NONE;
  }

  const uint8_t *frame() const { return buf_; }
  uint8_t length() const { return want_; }

 private:
  enum State { WAIT_START, WAIT_LEN, DATA };
  State state_ = WAIT_START;
  uint8_t buf_[lm::MAX_FRAME];
  uint8_t want_ = 0, got_ = 0;
  uint32_t lastByteMs_ = 0;
};

}  // namespace peb
