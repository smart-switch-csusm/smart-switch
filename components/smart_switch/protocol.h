// ESP-NOW message format shared by both nodes. Plain C++ (no ESPHome types) so it
// can be unit-tested on the host.
//
//  v0 (legacy, first release):  [type][payload...]            first byte is 0x10/0x11/0x20
//  v1+                       :  [version][type][payload...]   version is 0x01..0x0F
//
// The two ranges never overlap, so a receiver can always tell them apart.
// Type codes are unchanged from v0, so a v0 frame is just a v1 frame without the version byte.
//
// COMPATIBILITY RULE (nodes may update on different nights):
//   * Receive: accept every version <= PROTO_VERSION, including legacy v0.
//              A newer version is accepted if the type is known and the payload has at
//              least the known minimum length (extra trailing bytes are ignored).
//   * Send:    speak min(PROTO_VERSION, last version heard from the peer). Before anything
//              has been heard, speak v0. The peer's 30 s heartbeat settles it quickly.
//   * Each release must still understand the previous release's version.
//
// PAIRING messages (0x30-0x33) are new in v1 and are always sent as v1 frames: a node that
// cannot pair has nothing to pair with. See pairing.h for the handshake.
#pragma once
#include <cstddef>
#include <cstdint>

namespace proto {

constexpr uint8_t PROTO_VERSION = 1;
constexpr uint8_t MAX_FRAME = 32;

enum Type : uint8_t {
  FAN_CMD = 0x10,       // switch -> sensor, payload: [0 off | 1 on]
  FAN_STATE = 0x11,     // sensor -> switch, payload: [0 off | 1 on]  (also 30 s heartbeat)
  MAINT = 0x20,         // switch -> sensor, no payload: enter maintenance mode
  PAIR_REQ = 0x30,      // switch -> broadcast: [role][nonce x4]
  PAIR_OFFER = 0x31,    // sensor -> broadcast: [role][nonce x4][target MAC x6 = the switch]
  PAIR_CONFIRM = 0x32,  // switch -> broadcast: [nonce x4][target MAC x6 = the chosen sensor]
  PAIR_ACK = 0x33,      // sensor -> broadcast: [nonce x4][target MAC x6 = the switch]
};

enum Role : uint8_t { ROLE_SWITCH = 1, ROLE_SENSOR = 2 };

struct Msg {
  uint8_t version = 0;              // version the frame was written in (0 = legacy)
  uint8_t type = 0;
  uint8_t arg = 0;                  // first payload byte, 0 if none
  const uint8_t *payload = nullptr; // the whole payload (points into the received buffer)
  size_t plen = 0;
};

inline size_t min_payload(uint8_t type) {
  switch (type) {
    case FAN_CMD: case FAN_STATE: return 1;
    case MAINT: return 0;
    case PAIR_REQ: return 5;
    case PAIR_OFFER: return 11;
    case PAIR_CONFIRM: case PAIR_ACK: return 10;
    default: return 0;
  }
}
inline bool known_type(uint8_t t) {
  return t == FAN_CMD || t == FAN_STATE || t == MAINT || (t >= PAIR_REQ && t <= PAIR_ACK);
}
inline bool is_pairing(uint8_t t) { return t >= PAIR_REQ && t <= PAIR_ACK; }

// Returns true and fills `m` for a frame we understand.
inline bool decode(const uint8_t *d, size_t n, Msg &m) {
  if (d == nullptr || n == 0) return false;
  size_t off;
  if (d[0] >= 0x10) { m.version = 0; off = 0; }                 // legacy
  else if (d[0] >= 1 && d[0] <= 0x0F) { m.version = d[0]; off = 1; }
  else return false;                                            // 0x00 is invalid
  if (n <= off) return false;
  m.type = d[off];
  if (!known_type(m.type)) return false;
  if (is_pairing(m.type) && m.version == 0) return false;       // pairing exists only in v1+
  if (n - off - 1 < min_payload(m.type)) return false;
  m.plen = n - off - 1;
  m.payload = m.plen ? d + off + 1 : nullptr;
  m.arg = m.plen ? d[off + 1] : 0;
  return true;
}

// Writes a frame in `ver` (clamped to PROTO_VERSION). Returns length, 0 if buf too small.
inline size_t encode(uint8_t ver, uint8_t type, const uint8_t *payload, size_t plen, uint8_t *buf, size_t cap) {
  if (ver > PROTO_VERSION) ver = PROTO_VERSION;
  if (is_pairing(type) && ver == 0) ver = 1;                    // pairing is always v1+
  size_t off = (ver == 0) ? 0 : 1;
  if (cap < off + 1 + plen) return 0;
  if (off) buf[0] = ver;
  buf[off] = type;
  for (size_t i = 0; i < plen; i++) buf[off + 1 + i] = payload[i];
  return off + 1 + plen;
}

// Tracks what the peer speaks. Call seen() for every valid frame received.
struct Peer {
  uint8_t version = 0;  // speak legacy until we hear otherwise
  void seen(uint8_t v) { version = v; }   // peer may also downgrade (rolled back) - follow it
  uint8_t send_version() const { return version < PROTO_VERSION ? version : PROTO_VERSION; }
};

}  // namespace proto
