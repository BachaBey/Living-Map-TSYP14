// Host tests for the PEB's pure logic (no board needed):
//   c++ -std=c++17 -Wall -I include -I ../shared/living_map_protocol/src \
//       host_test/test_logic.cpp -o /tmp/peb_test && /tmp/peb_test
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "cable_link.h"
#include <lm_dedup.h>
#include "frame_store.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static std::vector<uint8_t> event(uint8_t origin, uint16_t msg, uint8_t seq, uint8_t ev,
                                  uint8_t nPrims = 1, uint8_t ttl = 3) {
  std::vector<uint8_t> f = {lm::FT_EVENT_BEACON, origin, uint8_t(msg >> 8), uint8_t(msg), ttl,
                            seq, 0, 0, 0, 42, ev, 7, nPrims};
  for (uint8_t i = 0; i < nPrims; i++) { f.push_back(lm::PRIM_FORWARD); f.push_back(100); }
  f.push_back(0);
  lm::seal(f.data(), f.size());
  return f;
}

static std::vector<uint8_t> go(uint8_t target, uint8_t mission, uint16_t msg = 1) {
  std::vector<uint8_t> f = {lm::FT_GO_TRIGGER, 0x00, uint8_t(msg >> 8), uint8_t(msg), 4, target, mission, 0};
  lm::seal(f.data(), f.size());
  return f;
}

static void testFrames() {
  auto e = event(0x01, 5, 1, lm::EV_GAS, 3);
  CHECK(e.size() == 14 + 2 * 3);
  CHECK(lm::isValidFrame(e.data(), e.size()));
  e[11] ^= 1;
  CHECK(!lm::isValidFrame(e.data(), e.size()));
  auto g = go(0x80, lm::EV_FIRE);
  CHECK(lm::isValidFrame(g.data(), g.size()));
  CHECK(!lm::isValidFrame(g.data(), 7));
  auto big = event(0x01, 1, 1, 0, 118);
  CHECK(big.size() == 250 && lm::isValidFrame(big.data(), big.size()));
}

static void testCable() {
  peb::CableParser p;
  auto e = event(0x02, 9, 1, lm::EV_FIRE, 2);
  uint8_t pkt[260];
  uint16_t n = peb::cableEncode(e.data(), e.size(), pkt);
  uint32_t t = 0;

  // noise before the packet, then the packet
  CHECK(p.feed(0x11, t) == p.NONE);
  peb::CableParser::Result r = p.NONE;
  for (uint16_t i = 0; i < n; i++) r = p.feed(pkt[i], t);
  CHECK(r == p.FRAME && p.length() == e.size() && memcmp(p.frame(), e.data(), e.size()) == 0);

  // keepalive
  CHECK(p.feed(peb::CABLE_START, t) == p.NONE);
  CHECK(p.feed(0, t) == p.KEEPALIVE);

  // corrupted packet is rejected, the next one still parses
  pkt[5] ^= 0xFF;
  for (uint16_t i = 0; i < n; i++) r = p.feed(pkt[i], t);
  CHECK(r == p.BAD);
  pkt[5] ^= 0xFF;
  for (uint16_t i = 0; i < n; i++) r = p.feed(pkt[i], t);
  CHECK(r == p.FRAME);

  // a packet cut short is abandoned after the byte timeout
  for (uint16_t i = 0; i < n / 2; i++) p.feed(pkt[i], t);
  t += 200;
  for (uint16_t i = 0; i < n; i++) r = p.feed(pkt[i], t);
  CHECK(r == p.FRAME);
}

static void testDedup() {
  lm::DedupCache<4> d(60000);
  CHECK(!d.checkAndInsert(1, 0));
  CHECK(d.checkAndInsert(1, 3000));      // 3 s rebroadcast: dup
  CHECK(d.checkAndInsert(1, 59999));
  CHECK(!d.checkAndInsert(1, 60000));    // expired: let through once more
  CHECK(d.checkAndInsert(1, 60001));
  // full cache evicts the oldest
  d.checkAndInsert(2, 61000); d.checkAndInsert(3, 62000); d.checkAndInsert(4, 63000);
  CHECK(!d.checkAndInsert(5, 64000));    // evicts key 1 (seen at 60000)
  CHECK(!d.checkAndInsert(1, 64001));
  // millis() wrap
  lm::DedupCache<4> w(60000);
  CHECK(!w.checkAndInsert(7, 0xFFFFF000u));
  CHECK(w.checkAndInsert(7, 0x00000100u));
}

static void testStoreAndBrief() {
  peb::FrameStore<16> s;
  // Writer 0x01: seq1 connectivity, seq2 gas, seq3 connectivity, seq4 fire
  auto a1 = event(0x01, 10, 1, lm::EV_CONNECTIVITY);
  auto a2 = event(0x01, 11, 2, lm::EV_GAS);
  auto a3 = event(0x01, 12, 3, lm::EV_CONNECTIVITY);
  auto a4 = event(0x01, 13, 4, lm::EV_FIRE);
  // Writer 0x02: seq1 connectivity, seq2 fire
  auto b1 = event(0x02, 1, 1, lm::EV_CONNECTIVITY);
  auto b2 = event(0x02, 2, 2, lm::EV_FIRE);
  // arrive out of order, with a duplicate
  for (auto *f : {&b2, &a4, &a1, &a3, &b1, &a2}) s.put(f->data(), f->size(), 0);
  CHECK(s.put(a2.data(), a2.size(), 0) == s.REFRESHED);
  CHECK(s.count() == 6);
  auto g = go(0x80, 1);
  CHECK(s.put(g.data(), g.size(), 0) == s.IGNORED);

  uint16_t idx[16];
  uint16_t n = s.buildBrief(lm::EV_FIRE, 1000, idx, 16, 180000, 120000);
  // fire at 0x01/seq4 needs 0x01 seq1-4; fire at 0x02/seq2 needs 0x02 seq1-2
  CHECK(n == 6);
  uint16_t want[][2] = {{1, 10}, {1, 11}, {1, 12}, {1, 13}, {2, 1}, {2, 2}};
  for (uint16_t i = 0; i < n && i < 6; i++) {
    CHECK(s.at(idx[i]).origin() == want[i][0] && s.at(idx[i]).msgId() == want[i][1]);
  }

  n = s.buildBrief(lm::EV_GAS, 1000, idx, 16, 180000, 120000);
  CHECK(n == 2 && s.at(idx[0]).msgId() == 10 && s.at(idx[1]).msgId() == 11);

  CHECK(s.buildBrief(lm::MISSION_EXPLORE, 1000, idx, 16, 180000, 120000) == 0);

  // Repair: one low-battery beacon; then everything silent except refreshed ones
  CHECK(s.markLowBattery(0x01, 12, 5000));
  n = s.buildBrief(lm::MISSION_REPAIR, 6000, idx, 16, 180000, 120000);
  CHECK(n == 1 && s.at(idx[0]).msgId() == 12);
  n = s.buildBrief(lm::MISSION_REPAIR, 5000 + 120000, idx, 16, 180000, 120000);
  CHECK(n == 0);  // low-battery flag cleared after the hold time
  for (auto *f : {&a1, &a2, &a3, &a4, &b1}) s.put(f->data(), f->size(), 170000);
  n = s.buildBrief(lm::MISSION_REPAIR, 190000, idx, 16, 180000, 120000);
  CHECK(n == 1 && s.at(idx[0]).origin() == 0x02 && s.at(idx[0]).msgId() == 2);  // b2 went silent
}

static void testSecondRun() {
  // Writer 0x03 reloads and starts a second run: seq restarts, msg_id keeps growing
  peb::FrameStore<16> s;
  auto r1s1 = event(0x03, 1, 1, lm::EV_CONNECTIVITY);
  auto r1s2 = event(0x03, 2, 2, lm::EV_CONNECTIVITY);
  auto r2s1 = event(0x03, 3, 1, lm::EV_CONNECTIVITY);
  auto r2s2 = event(0x03, 4, 2, lm::EV_CONNECTIVITY);
  auto r2s3 = event(0x03, 5, 3, lm::EV_VICTIM_ALIVE);
  for (auto *f : {&r1s1, &r1s2, &r2s1, &r2s2, &r2s3}) s.put(f->data(), f->size(), 0);
  uint16_t idx[16];
  uint16_t n = s.buildBrief(lm::EV_VICTIM_ALIVE, 0, idx, 16, 180000, 120000);
  CHECK(n == 3);
  CHECK(s.at(idx[0]).msgId() == 3 && s.at(idx[1]).msgId() == 4 && s.at(idx[2]).msgId() == 5);
}

int main() {
  testFrames();
  testCable();
  testDedup();
  testStoreAndBrief();
  testSecondRun();
  if (failures) { printf("%d check(s) failed\n", failures); return 1; }
  printf("all PEB logic tests passed\n");
  return 0;
}
