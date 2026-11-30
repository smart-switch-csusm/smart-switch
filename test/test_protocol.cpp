// Unit tests for logic/protocol.h (ESP-NOW message format).
// Build: g++ -std=c++17 test_protocol.cpp -o test_protocol && ./test_protocol
#include "../components/smart_switch/protocol.h"
#include <cstdio>
#include <cstring>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
using namespace proto;
int main() {
  uint8_t b[MAX_FRAME]; Msg m; uint8_t on = 1, off = 0;
  // round trips, every version
  for (uint8_t v = 0; v <= 1; v++) {
    size_t n = encode(v, FAN_CMD, &on, 1, b, sizeof b);
    CHECK(n == (v ? 3u : 2u)); CHECK(decode(b, n, m)); CHECK(m.version == v && m.type == FAN_CMD && m.arg == 1);
    n = encode(v, FAN_STATE, &off, 1, b, sizeof b);
    CHECK(decode(b, n, m)); CHECK(m.type == FAN_STATE && m.arg == 0);
    n = encode(v, MAINT, nullptr, 0, b, sizeof b);
    CHECK(decode(b, n, m)); CHECK(m.type == MAINT);
  }
  // exact legacy bytes from the first release must still decode
  const uint8_t l1[] = {0x10, 0x01}, l2[] = {0x11, 0x00}, l3[] = {0x20};
  CHECK(decode(l1, 2, m) && m.version == 0 && m.type == FAN_CMD && m.arg == 1);
  CHECK(decode(l2, 2, m) && m.type == FAN_STATE && m.arg == 0);
  CHECK(decode(l3, 1, m) && m.type == MAINT);
  // and v1 frames use the exact legacy type codes
  size_t n = encode(1, FAN_CMD, &on, 1, b, sizeof b);
  CHECK(b[0] == 0x01 && b[1] == 0x10 && b[2] == 0x01);
  // rejects
  CHECK(!decode(nullptr, 0, m));
  const uint8_t z[] = {0x00, 0x10, 0x01}; CHECK(!decode(z, 3, m));           // version 0 byte invalid
  const uint8_t trunc[] = {0x10}; CHECK(!decode(trunc, 1, m));              // missing payload
  const uint8_t trunc1[] = {0x01, 0x10}; CHECK(!decode(trunc1, 2, m));
  const uint8_t only[] = {0x01}; CHECK(!decode(only, 1, m));
  const uint8_t unk[] = {0x01, 0x7F, 0x00}; CHECK(!decode(unk, 3, m));      // unknown type
  const uint8_t junk[] = {0xFF, 0x00}; CHECK(!decode(junk, 2, m));          // 0xFF = legacy range, unknown type
  // forward compat: future v3 frame, extra trailing bytes ignored, known prefix read
  const uint8_t fut[] = {0x03, 0x11, 0x01, 0xAA, 0xBB};
  CHECK(decode(fut, 5, m) && m.version == 3 && m.type == FAN_STATE && m.arg == 1);
  // encode clamps and checks capacity
  CHECK(encode(9, FAN_CMD, &on, 1, b, sizeof b) == 3 && b[0] == PROTO_VERSION);
  CHECK(encode(1, FAN_CMD, &on, 1, b, 2) == 0);
  // peer-version negotiation: old peer, new peer, rollback
  Peer p; CHECK(p.send_version() == 0);
  p.seen(0); CHECK(p.send_version() == 0);          // peer still on legacy firmware
  p.seen(1); CHECK(p.send_version() == 1);          // peer updated
  p.seen(3); CHECK(p.send_version() == 1);          // peer is newer: we cap at ours
  p.seen(0); CHECK(p.send_version() == 0);          // peer rolled back
  // cross-release: old node (v0 only) must be able to decode what a new node sends it while peer==0
  Peer q; n = encode(q.send_version(), FAN_STATE, &on, 1, b, sizeof b);
  CHECK(n == 2 && b[0] == 0x11);                    // byte-identical to the first release
  printf(fails ? "%d FAILED\n" : "all protocol tests passed\n", fails);
  return fails != 0;
}
