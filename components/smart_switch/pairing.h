// Automatic pairing between one switch node and one sensor node over ESP-NOW.
//
// Plain C++ with no ESPHome types: the firmware and test/test_pairing.cpp compile this
// same file, so what is tested is what ships.
//
// HANDSHAKE (all frames are ESP-NOW broadcasts, because neither node knows the other yet):
//
//   switch                                   sensor
//   PAIR_REQ   [SWITCH, nonce]      ---->    in its window? engage this switch
//              <----  PAIR_OFFER  [SENSOR, nonce, switch MAC]
//   pick the first offer
//   PAIR_CONFIRM [nonce, sensor MAC] ---->   engaged switch + matching nonce? SAVE switch MAC
//              <----  PAIR_ACK    [nonce, switch MAC]
//   SAVE sensor MAC
//
// - The nonce is a random 32-bit number chosen by the switch for each pairing attempt, so
//   frames from an old attempt or another kit can't complete this one.
// - Every reply names its target MAC, so with two kits on one bench each frame is only acted
//   on by the node it is meant for.
// - Lost frames: the switch repeats REQ / CONFIRM every second; the sensor re-sends OFFER
//   and ACK for repeats of the same attempt.
//
// WHEN PAIRING IS ALLOWED (there is no shared secret, so the windows are the protection):
//   switch: pairing mode on boot while unpaired, or when the user holds the light button.
//           Lasts SWITCH_WINDOW_MS.
//   sensor: always while unpaired; once paired, only within SENSOR_WINDOW_MS after power-up.
//           To re-pair a sensor, power-cycle it (breaker) and start pairing on the switch.
//           Exception: its CURRENT partner switch may always re-pair (same device; this lets a
//           switch that missed the final ACK complete instead of leaving the kit half-paired).
//   Optional: min_rssi ignores pairing frames from far-away radios (e.g. another bench).
//
// A failed attempt never erases an existing pairing.
#pragma once
#include <cstdint>
#include <cstring>
#include "protocol.h"

namespace pairing {

constexpr uint32_t SWITCH_WINDOW_MS = 180000;   // switch pairing mode lasts 3 min
constexpr uint32_t SENSOR_WINDOW_MS = 180000;   // paired sensor accepts re-pairing 3 min after power-up
constexpr uint32_t RESEND_MS = 1000;            // REQ / CONFIRM repeat interval
constexpr uint32_t CONFIRM_TIMEOUT_MS = 10000;  // switch gives up on a silent chosen sensor
constexpr uint32_t ENGAGE_TIMEOUT_MS = 5000;    // sensor stops waiting for a switch's CONFIRM

using Mac = uint8_t[6];

inline uint64_t mac_to_u64(const uint8_t *m) {
  uint64_t v = 0;
  for (int i = 0; i < 6; i++) v = (v << 8) | m[i];
  return v;
}
inline void u64_to_mac(uint64_t v, uint8_t *m) {
  for (int i = 5; i >= 0; i--) { m[i] = v & 0xFF; v >>= 8; }
}

enum class Event : uint8_t { NONE, PAIRED, FAILED };

struct Out {
  size_t len = 0;               // > 0: broadcast buf[0..len)
  uint8_t buf[proto::MAX_FRAME]{};
  Event event = Event::NONE;    // PAIRED: save `peer` to flash and add it as an ESP-NOW peer
  uint64_t peer = 0;
};

class Pairing {
 public:
  // role: ROLE_SWITCH or ROLE_SENSOR. self: this node's MAC. stored_peer: from flash (0 = none).
  // now_ms: millis() at power-up.
  void begin(uint8_t role, const uint8_t *self, uint64_t stored_peer, uint32_t now_ms) {
    role_ = role;
    memcpy(self_, self, 6);
    peer_ = stored_peer;
    boot_ms_ = now_ms;
    state_ = State::IDLE;
  }

  void set_min_rssi(int8_t rssi) { min_rssi_ = rssi; }

  bool paired() const { return peer_ != 0; }
  uint64_t peer() const { return peer_; }
  bool active() const { return state_ != State::IDLE; }
  const char *status() const {
    switch (state_) {
      case State::SEARCHING: return "searching";
      case State::CONFIRMING: return "confirming";
      default: return paired() ? "paired" : "unpaired";
    }
  }

  // Switch only: start a pairing attempt. nonce must be random (esp_random()).
  void start(uint32_t now_ms, uint32_t nonce) {
    if (role_ != proto::ROLE_SWITCH) return;
    nonce_ = nonce;
    window_end_ = now_ms + SWITCH_WINDOW_MS;
    state_ = State::SEARCHING;
    last_send_ = now_ms - RESEND_MS;  // send the first REQ on the next tick
  }

  // Call regularly (e.g. every 200 ms). Returns a frame to broadcast and/or an event.
  Out tick(uint32_t now_ms) {
    Out o;
    if (role_ != proto::ROLE_SWITCH || state_ == State::IDLE) return o;
    if ((int32_t) (now_ms - window_end_) >= 0) {
      state_ = State::IDLE;
      o.event = Event::FAILED;
      return o;
    }
    if (state_ == State::CONFIRMING && (int32_t) (now_ms - confirm_deadline_) >= 0) {
      state_ = State::SEARCHING;  // chosen sensor went quiet: look again
    }
    if (now_ms - last_send_ >= RESEND_MS) {
      last_send_ = now_ms;
      if (state_ == State::SEARCHING) write_req_(o);
      else write_confirm_(o);
    }
    return o;
  }

  // Call for every ESP-NOW frame from a sender that is not our current peer.
  Out on_frame(uint32_t now_ms, const uint8_t *src, const uint8_t *data, size_t len, int8_t rssi) {
    Out o;
    proto::Msg m;
    if (!proto::decode(data, len, m) || !proto::is_pairing(m.type)) return o;
    if (rssi < min_rssi_) return o;
    const uint8_t *p = m.payload;
    if (role_ == proto::ROLE_SENSOR) sensor_frame_(now_ms, src, m.type, p, o);
    else switch_frame_(now_ms, src, m.type, p, o);
    return o;
  }

 private:
  enum class State : uint8_t { IDLE, SEARCHING, CONFIRMING };

  static uint32_t rd32_(const uint8_t *p) {
    return (uint32_t) p[0] << 24 | (uint32_t) p[1] << 16 | (uint32_t) p[2] << 8 | p[3];
  }
  static void wr32_(uint8_t *p, uint32_t v) {
    p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
  }
  bool is_self_(const uint8_t *mac) const { return memcmp(mac, self_, 6) == 0; }

  void send_(Out &o, uint8_t type, const uint8_t *payload, size_t plen) {
    o.len = proto::encode(proto::PROTO_VERSION, type, payload, plen, o.buf, sizeof o.buf);
  }
  void write_req_(Out &o) {
    uint8_t pl[5] = {proto::ROLE_SWITCH};
    wr32_(pl + 1, nonce_);
    send_(o, proto::PAIR_REQ, pl, 5);
  }
  void write_confirm_(Out &o) {
    uint8_t pl[10];
    wr32_(pl, nonce_);
    memcpy(pl + 4, chosen_, 6);
    send_(o, proto::PAIR_CONFIRM, pl, 10);
  }

  // ---------------- switch side ----------------
  void switch_frame_(uint32_t now_ms, const uint8_t *src, uint8_t type, const uint8_t *p, Out &o) {
    if (type == proto::PAIR_OFFER && state_ == State::SEARCHING) {
      if (p[0] != proto::ROLE_SENSOR || rd32_(p + 1) != nonce_ || !is_self_(p + 5)) return;
      memcpy(chosen_, src, 6);
      state_ = State::CONFIRMING;
      confirm_deadline_ = now_ms + CONFIRM_TIMEOUT_MS;
      last_send_ = now_ms;
      write_confirm_(o);
    } else if (type == proto::PAIR_ACK && state_ == State::CONFIRMING) {
      if (rd32_(p) != nonce_ || !is_self_(p + 4) || memcmp(src, chosen_, 6) != 0) return;
      peer_ = mac_to_u64(src);
      state_ = State::IDLE;
      o.event = Event::PAIRED;
      o.peer = peer_;
    }
  }

  // ---------------- sensor side ----------------
  bool sensor_open_(uint32_t now_ms) const {
    return !paired() || (!window_closed_ && now_ms - boot_ms_ < SENSOR_WINDOW_MS);
  }

  void sensor_frame_(uint32_t now_ms, const uint8_t *src, uint8_t type, const uint8_t *p, Out &o) {
    if (type == proto::PAIR_REQ) {
      if (p[0] != proto::ROLE_SWITCH) return;
      const uint32_t nonce = rd32_(p + 1);
      // Our current partner may always (re-)pair with us: it is the same device, and this lets
      // a switch that missed our ACK finish the job instead of leaving us half-paired.
      const bool from_partner = paired() && peer_ == mac_to_u64(src);
      if (!sensor_open_(now_ms) && !from_partner) return;
      const bool same = engaged_ && memcmp(src, eng_mac_, 6) == 0 && nonce == eng_nonce_;
      const bool expired = !engaged_ || now_ms - eng_since_ >= ENGAGE_TIMEOUT_MS;
      if (!same && !expired) return;  // busy with another switch
      if (!same) {
        engaged_ = true;
        memcpy(eng_mac_, src, 6);
        eng_nonce_ = nonce;
      }
      eng_since_ = now_ms;
      uint8_t pl[11] = {proto::ROLE_SENSOR};
      wr32_(pl + 1, nonce);
      memcpy(pl + 5, src, 6);
      send_(o, proto::PAIR_OFFER, pl, 11);
    } else if (type == proto::PAIR_CONFIRM) {
      if (!is_self_(p + 4)) return;  // confirming some other sensor
      const uint32_t nonce = rd32_(p);
      const bool repeat_of_done = acked_ && memcmp(src, ack_mac_, 6) == 0 && nonce == ack_nonce_;
      const bool ours = engaged_ && memcmp(src, eng_mac_, 6) == 0 && nonce == eng_nonce_;
      if (!repeat_of_done && !ours) return;
      if (ours && !repeat_of_done) {
        if (peer_ == mac_to_u64(src)) {  // re-pairing with the partner we already have
          acked_ = true;
          memcpy(ack_mac_, src, 6);
          ack_nonce_ = nonce;
          engaged_ = false;
          uint8_t pl[10];
          wr32_(pl, nonce);
          memcpy(pl + 4, src, 6);
          send_(o, proto::PAIR_ACK, pl, 10);
          return;  // nothing new to save
        }
        peer_ = mac_to_u64(src);
        acked_ = true;
        memcpy(ack_mac_, src, 6);
        ack_nonce_ = nonce;
        engaged_ = false;
        window_closed_ = true;  // one pairing per power-up
        o.event = Event::PAIRED;
        o.peer = peer_;
      }
      uint8_t pl[10];
      wr32_(pl, nonce);
      memcpy(pl + 4, src, 6);
      send_(o, proto::PAIR_ACK, pl, 10);  // (re-)acknowledge, also for a lost ACK
    }
  }

  uint8_t role_ = 0;
  uint8_t self_[6]{};
  uint64_t peer_ = 0;
  uint32_t boot_ms_ = 0;
  int8_t min_rssi_ = -127;
  State state_ = State::IDLE;
  // switch
  uint32_t nonce_ = 0, window_end_ = 0, confirm_deadline_ = 0, last_send_ = 0;
  uint8_t chosen_[6]{};
  // sensor
  bool engaged_ = false, acked_ = false, window_closed_ = false;
  uint8_t eng_mac_[6]{}, ack_mac_[6]{};
  uint32_t eng_nonce_ = 0, eng_since_ = 0, ack_nonce_ = 0;
};

// Firmware singletons (one pairing state machine per node). pending() holds the latest
// result for the YAML's pair_apply script to act on (send the frame, save the partner).
inline Pairing &instance() {
  static Pairing p;
  return p;
}
inline Out &pending() {
  static Out o;
  return o;
}

}  // namespace pairing
