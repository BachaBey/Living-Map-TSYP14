// c++ -std=c++17 -Wall -I include -I ../shared/living_map_protocol/src host_test/test_core.cpp -o /tmp/beacon_test && /tmp/beacon_test
#include <cstdio>
#include <vector>
#include "beacon_core.h"
using namespace beacon;
typedef std::vector<uint8_t> V;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

static V event(uint16_t msg, uint8_t ttl, uint8_t prims = 1) {
  V f = {1, 1, uint8_t(msg >> 8), uint8_t(msg), ttl, 1, 0, 0, 0, 9, lm::EV_FIRE, 7, prims};
  for (int i = 0; i < prims; i++) { f.push_back(0); f.push_back(100); }
  f.push_back(0); lm::seal(f.data(), f.size()); return f;
}
static V wrap(const V &f, const uint8_t *mac) {
  V p = {PT_LOAD}; p.insert(p.end(), mac, mac + 6); p.insert(p.end(), f.begin(), f.end());
  p.push_back(0); lm::seal(p.data(), p.size()); return p;
}

int main() {
  uint8_t mac[6] = {1, 2, 3, 4, 5, 6}, other[6] = {1, 2, 3, 4, 5, 7};
  Core c(60000);
  V a = event(1, 3), b = event(2, 3), p = wrap(a, mac);
  const uint8_t *f; uint16_t n;

  CHECK(c.handle(b.data(), b.size(), 0) == SILENT && !c.loaded());  // mesh never loads it
  CHECK(Core::parseLoad(p.data(), p.size(), mac, f, n) && n == a.size());
  CHECK(!Core::parseLoad(p.data(), p.size(), other, f, n));
  V bad = p; bad[9] ^= 1; CHECK(!Core::parseLoad(bad.data(), bad.size(), mac, f, n));
  CHECK(!lm::isValidFrame(p.data(), p.size()));                     // never relayed
  V big = wrap(event(3, 3, 114), mac);
  CHECK(big.size() == 250 && Core::parseLoad(big.data(), big.size(), mac, f, n));

  CHECK(c.check(a.data(), a.size()) == LOAD_OK && c.set(a.data(), a.size()));
  CHECK(c.check(a.data(), a.size()) == LOAD_OK);                    // retry after lost ACK
  CHECK(c.check(b.data(), b.size()) == LOAD_BUSY);
  CHECK(c.check(a.data(), a.size() - 1) == LOAD_INVALID);
  uint8_t ack[LOAD_ACK_LEN]; Core::buildAck(ack, mac, LOAD_OK, a.data() + 1);
  CHECK(lm::checksumOk(ack, sizeof ack) && ack[10] == 1);

  V e = a; CHECK(c.handle(e.data(), e.size(), 0) == DUP);           // own frame
  e = b; CHECK(c.handle(e.data(), e.size(), 0) == RELAY && e[lm::OFF_TTL] == 2 && lm::isValidFrame(e.data(), e.size()));
  e = b; CHECK(c.handle(e.data(), e.size(), 59999) == DUP);
  e = b; CHECK(c.handle(e.data(), e.size(), 60000) == RELAY);
  e = event(4, 1); CHECK(c.handle(e.data(), e.size(), 0) == EXPIRED);
  e = event(5, 0); CHECK(c.handle(e.data(), e.size(), 0) == EXPIRED);
  e = event(6, 3); e[6] ^= 1; CHECK(c.handle(e.data(), e.size(), 0) == BAD);
  if (failures) printf("%d FAILED\n", failures); else printf("all passed\n");
  return failures != 0;
}
