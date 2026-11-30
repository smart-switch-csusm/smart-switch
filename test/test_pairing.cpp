// Tests for components/smart_switch/pairing.h with a simulated ESP-NOW radio.
//
// Build & run:  g++ -std=c++17 -O2 -I../components/smart_switch test_pairing.cpp -o test_pairing && ./test_pairing
//
// The simulated radio delivers every broadcast to every other node after 5-30 ms, drops a
// chosen fraction of frames, and reports a signal strength (RSSI) from the distance between
// nodes: rssi = -40 - 20*log10(distance in m). Below -95 dBm (~560 m) a frame is not received.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <random>
#include <string>
#include <vector>
#include "pairing.h"

using pairing::Event;
using pairing::Pairing;

static int g_fail = 0, g_pass = 0;
static void check(bool ok, const std::string &what) {
  std::printf("    [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
  (ok ? g_pass : g_fail)++;
}

struct Node {
  std::string name;
  uint8_t role;
  uint8_t mac[6];
  double x = 0, y = 0;
  uint64_t flash = 0;  // stored partner, survives reboots
  Pairing p;
  int paired_events = 0, failed_events = 0;
  void boot(uint32_t now, int8_t min_rssi) {
    p = Pairing();
    p.begin(role, mac, flash, now);
    p.set_min_rssi(min_rssi);
    // firmware rule: a switch with no partner starts pairing on its own at power-up
    if (role == proto::ROLE_SWITCH && flash == 0) p.start(now, rand_nonce());
  }
  static uint32_t rand_nonce() {
    static std::mt19937 r(777);
    return r();
  }
};

struct Frame {
  uint32_t at;
  int from, to;
  std::vector<uint8_t> data;
  int8_t rssi;
};

struct Sim {
  std::vector<Node> nodes;
  std::vector<Frame> air;
  std::mt19937 rng;
  double loss = 0.0;
  int8_t min_rssi = -127;
  uint32_t now = 0;
  std::function<bool(const Node &, const std::vector<uint8_t> &)> drop_rule;  // extra targeted loss

  explicit Sim(uint32_t seed) : rng(seed) {}

  int add(const std::string &name, uint8_t role, uint8_t last_byte, double x, double y = 0) {
    Node n;
    n.name = name;
    n.role = role;
    const uint8_t base[6] = {0x94, 0xB9, 0x7E, 0x00, role, last_byte};
    memcpy(n.mac, base, 6);
    n.x = x;
    n.y = y;
    nodes.push_back(n);
    return (int) nodes.size() - 1;
  }
  void boot(int i) { nodes[i].boot(now, min_rssi); }
  void boot_all() {
    for (size_t i = 0; i < nodes.size(); i++) boot((int) i);
  }

  void emit(int from, const pairing::Out &o) {
    if (o.event == Event::PAIRED) {
      nodes[from].flash = o.peer;  // firmware: save to flash, add ESP-NOW peer
      nodes[from].paired_events++;
    }
    if (o.event == Event::FAILED) nodes[from].failed_events++;
    if (o.len == 0) return;
    std::uniform_real_distribution<double> u(0, 1);
    std::uniform_int_distribution<int> delay(5, 30);
    for (size_t to = 0; to < nodes.size(); to++) {
      if ((int) to == from) continue;
      std::vector<uint8_t> d(o.buf, o.buf + o.len);
      if (u(rng) < loss) continue;
      if (drop_rule && drop_rule(nodes[from], d)) continue;
      double dist = std::hypot(nodes[from].x - nodes[to].x, nodes[from].y - nodes[to].y);
      double r = -40.0 - 20.0 * std::log10(std::max(dist, 0.1));
      if (r < -95.0) continue;  // below receiver sensitivity: out of range
      int8_t rssi = (int8_t) std::max(-127.0, std::min(0.0, r));
      air.push_back({now + (uint32_t) delay(rng), from, (int) to, d, rssi});
    }
  }

  void run(uint32_t ms) {
    const uint32_t end = now + ms;
    for (; now < end; now += 5) {
      for (size_t i = 0; i < air.size();) {
        if (air[i].at <= now) {
          Frame f = air[i];
          air.erase(air.begin() + i);
          Node &n = nodes[f.to];
          // firmware: pairing frames always go to the pairing logic (even from the partner, so a
          // lost ACK can be re-sent); other frames from the partner go to the fan/light logic
          proto::Msg m;
          if (!proto::decode(f.data.data(), f.data.size(), m) || !proto::is_pairing(m.type)) continue;
          emit(f.to, n.p.on_frame(now, nodes[f.from].mac, f.data.data(), f.data.size(), f.rssi));
        } else {
          i++;
        }
      }
      if (now % 200 == 0)
        for (size_t i = 0; i < nodes.size(); i++) emit((int) i, nodes[i].p.tick(now));
    }
  }

  bool linked(int a, int b) const {
    return nodes[a].flash == pairing::mac_to_u64(nodes[b].mac) &&
           nodes[b].flash == pairing::mac_to_u64(nodes[a].mac);
  }
  // Every stored pairing is mutual (nobody points at a node that doesn't point back).
  bool all_mutual() const {
    for (size_t i = 0; i < nodes.size(); i++) {
      if (!nodes[i].flash) continue;
      bool ok = false;
      for (size_t j = 0; j < nodes.size(); j++)
        if (pairing::mac_to_u64(nodes[j].mac) == nodes[i].flash)
          ok = nodes[j].flash == pairing::mac_to_u64(nodes[i].mac) && nodes[j].role != nodes[i].role;
      if (!ok) return false;
    }
    return true;
  }
};

static void header(const char *t) { std::printf("\n%s\n", t); }

int main() {
  using proto::ROLE_SENSOR;
  using proto::ROLE_SWITCH;

  header("1. Fresh kit: both unpaired, powered up together");
  {
    Sim s(1);
    int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 0.5);
    s.boot_all();
    s.run(5000);
    check(s.linked(w, se), "paired with each other within 5 s");
    check(s.nodes[w].paired_events == 1 && s.nodes[se].paired_events == 1, "each node saved exactly once");
    check(!s.nodes[w].p.active(), "switch left pairing mode");
  }

  header("2. Packet loss 30%, 200 random seeds");
  {
    int ok = 0, mutual = 0;
    uint32_t worst = 0;
    for (uint32_t seed = 1; seed <= 200; seed++) {
      Sim s(seed);
      s.loss = 0.30;
      int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 0.5);
      s.boot_all();
      uint32_t t = 0;
      while (t < 180000 && !s.linked(w, se)) { s.run(500); t += 500; }
      s.run(15000);  // let any repeats settle
      if (s.linked(w, se)) ok++;
      if (s.all_mutual()) mutual++;
      worst = std::max(worst, t);
    }
    std::printf("    paired %d/200, mutual %d/200, slowest %.1f s\n", ok, mutual, worst / 1000.0);
    check(ok == 200, "always pairs despite 30% loss");
    check(mutual == 200, "never ends half-paired");
  }

  header("3. Two kits on one bench at the same time, no signal-strength limit, 200 seeds");
  {
    int both = 0, mutual = 0;
    for (uint32_t seed = 1; seed <= 200; seed++) {
      Sim s(seed);
      s.loss = 0.10;
      s.add("switch A", ROLE_SWITCH, 1, 0);
      s.add("sensor A", ROLE_SENSOR, 1, 0.3);
      s.add("switch B", ROLE_SWITCH, 2, 1.0);
      s.add("sensor B", ROLE_SENSOR, 2, 1.3);
      s.boot_all();
      s.run(60000);
      int n = 0;
      for (auto &nd : s.nodes) n += nd.flash != 0;
      if (n == 4) both++;
      if (s.all_mutual()) mutual++;
    }
    std::printf("    all four paired %d/200, every pairing mutual %d/200\n", both, mutual);
    check(mutual == 200, "pairings are always mutual (no node left pointing at a stranger)");
    check(both == 200, "both kits end up paired");
    std::printf("    note: without a signal-strength limit a kit can pair crosswise (switch A with sensor B).\n");
  }

  header("4. Two kits 3 m apart with min_rssi = -45 dBm, 200 seeds");
  {
    int right = 0;
    for (uint32_t seed = 1; seed <= 200; seed++) {
      Sim s(seed);
      s.loss = 0.10;
      s.min_rssi = -45;  // ~1.8 m in this radio model (kit 0.3 m apart, other kit 3 m away)
      int wa = s.add("switch A", ROLE_SWITCH, 1, 0), sa = s.add("sensor A", ROLE_SENSOR, 1, 0.3);
      int wb = s.add("switch B", ROLE_SWITCH, 2, 3.0), sb = s.add("sensor B", ROLE_SENSOR, 2, 3.3);
      s.boot_all();
      s.run(30000);
      if (s.linked(wa, sa) && s.linked(wb, sb)) right++;
    }
    std::printf("    correct kit pairing %d/200\n", right);
    check(right == 200, "each switch pairs with its own sensor");
  }

  header("5. A neighbor's switch starts pairing an hour after install");
  {
    Sim s(5);
    int w = s.add("my switch", ROLE_SWITCH, 1, 0), se = s.add("my sensor", ROLE_SENSOR, 1, 2);
    s.boot_all();
    s.run(10000);
    bool before = s.linked(w, se);
    int nb = s.add("neighbor switch", ROLE_SWITCH, 9, 5);
    s.run(3600000 - 10000);
    s.boot(nb);  // unpaired -> pairing mode
    s.run(200000);
    check(before, "kit paired at install");
    check(s.linked(w, se), "sensor stays with its own switch (window closed after power-up)");
    check(s.nodes[nb].flash == 0 && s.nodes[nb].failed_events == 1, "neighbor's switch gives up after 3 min");
  }

  header("6. Replacement switch: old one removed, sensor power-cycled, new one installed");
  {
    Sim s(6);
    int old_w = s.add("old switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 2);
    s.boot_all();
    s.run(10000);
    bool before = s.linked(old_w, se);
    s.nodes[old_w].x = 1000;  // removed from the house: out of range
    int nw = s.add("new switch", ROLE_SWITCH, 7, 0);
    s.run(1000);
    s.boot(se);  // breaker off/on
    s.boot(nw);
    s.run(20000);
    check(before, "originally paired");
    check(s.linked(nw, se), "sensor re-pairs with the replacement switch");
  }

  header("7. Re-pair button on a paired switch while its sensor is unpowered");
  {
    Sim s(7);
    int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 2);
    s.boot_all();
    s.run(10000);
    uint64_t kept = s.nodes[w].flash;
    s.nodes[se].x = 1000;                                // sensor off / out of range
    s.nodes[w].p.start(s.now, Node::rand_nonce());       // user holds the light button
    s.run(200000);
    check(s.nodes[w].failed_events == 1, "attempt times out after 3 min");
    check(s.nodes[w].flash == kept, "existing pairing is kept");
  }

  header("7b. Re-pair button on a paired switch with its own sensor present");
  {
    Sim s(71);
    int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 2);
    s.boot_all();
    s.run(400000);                                       // long after the sensor's window closed
    s.nodes[w].p.start(s.now, Node::rand_nonce());
    s.run(20000);
    check(s.linked(w, se) && !s.nodes[w].p.active(), "re-confirms the same pairing quickly");
    check(s.nodes[se].paired_events == 1, "sensor does not rewrite its flash for the same partner");
  }

  header("8. Lost ACKs: the first three acknowledgements never arrive");
  {
    Sim s(8);
    int dropped = 0;
    s.drop_rule = [&](const Node &from, const std::vector<uint8_t> &d) {
      proto::Msg m;
      if (proto::decode(d.data(), d.size(), m) && m.type == proto::PAIR_ACK && from.role == ROLE_SENSOR && dropped < 3) {
        dropped++;
        return true;
      }
      return false;
    };
    int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 0.5);
    s.boot_all();
    s.run(15000);
    check(dropped == 3, "three ACKs were dropped");
    check(s.linked(w, se), "switch still completes by repeating CONFIRM");
    check(s.nodes[se].paired_events == 1, "sensor saved once, re-ACKed the repeats");
  }

  header("9. Forged and stray frames sent to an unpaired sensor");
  {
    Pairing p;
    uint8_t me[6] = {1, 2, 3, 4, 5, 6}, sw[6] = {9, 9, 9, 9, 9, 9}, other[6] = {7, 7, 7, 7, 7, 7};
    p.begin(ROLE_SENSOR, me, 0, 0);
    auto frame = [](uint8_t type, std::vector<uint8_t> pl) {
      pairing::Out o;
      o.len = proto::encode(1, type, pl.data(), pl.size(), o.buf, sizeof o.buf);
      return std::vector<uint8_t>(o.buf, o.buf + o.len);
    };
    auto confirm = [&](uint32_t nonce, const uint8_t *target) {
      std::vector<uint8_t> pl = {uint8_t(nonce >> 24), uint8_t(nonce >> 16), uint8_t(nonce >> 8), uint8_t(nonce)};
      pl.insert(pl.end(), target, target + 6);
      return frame(proto::PAIR_CONFIRM, pl);
    };
    auto f = confirm(0x11223344, me);
    pairing::Out o = p.on_frame(100, sw, f.data(), f.size(), -40);
    check(o.event == Event::NONE && o.len == 0, "CONFIRM without a prior REQ/OFFER is ignored");
    auto req = frame(proto::PAIR_REQ, {proto::ROLE_SWITCH, 0x11, 0x22, 0x33, 0x44});
    o = p.on_frame(200, sw, req.data(), req.size(), -40);
    check(o.len > 0, "real REQ gets an OFFER");
    f = confirm(0x99999999, me);
    o = p.on_frame(300, sw, f.data(), f.size(), -40);
    check(o.event == Event::NONE, "CONFIRM with the wrong nonce is ignored");
    f = confirm(0x11223344, other);
    o = p.on_frame(400, sw, f.data(), f.size(), -40);
    check(o.event == Event::NONE, "CONFIRM for a different sensor is ignored");
    f = confirm(0x11223344, me);
    o = p.on_frame(500, other, f.data(), f.size(), -40);
    check(o.event == Event::NONE, "CONFIRM from a different switch is ignored");
    const uint8_t legacy_fan[] = {0x10, 0x01}, legacy_pair[] = {0x32, 0x11, 0x22, 0x33, 0x44, 1, 2, 3, 4, 5, 6};
    o = p.on_frame(600, sw, legacy_fan, 2, -40);
    check(o.event == Event::NONE && o.len == 0, "fan command from a stranger is ignored");
    o = p.on_frame(700, sw, legacy_pair, sizeof legacy_pair, -40);
    check(o.event == Event::NONE && o.len == 0, "pairing frame without a version byte is rejected");
    o = p.on_frame(800, sw, f.data(), f.size(), -40);
    check(o.event == Event::PAIRED && p.peer() == pairing::mac_to_u64(sw), "the genuine CONFIRM pairs");
  }

  header("10. Reboot keeps the pairing");
  {
    Sim s(10);
    int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 2);
    s.boot_all();
    s.run(10000);
    s.boot(w);
    s.boot(se);
    s.run(10000);
    check(s.linked(w, se), "still paired after both reboot");
    check(!s.nodes[w].p.active(), "a paired switch does not start pairing on its own at boot");
  }

  header("11. Harsh radio: 50% packet loss, 200 seeds");
  {
    int ok = 0, mutual = 0;
    for (uint32_t seed = 1; seed <= 200; seed++) {
      Sim s(seed);
      s.loss = 0.50;
      int w = s.add("switch", ROLE_SWITCH, 1, 0), se = s.add("sensor", ROLE_SENSOR, 1, 0.5);
      s.boot_all();
      s.run(200000);
      if (s.linked(w, se)) ok++;
      if (s.all_mutual()) mutual++;
    }
    std::printf("    paired %d/200, mutual %d/200\n", ok, mutual);
    check(mutual == 200, "never ends half-paired, even at 50% loss");
    check(ok >= 198, "pairs in at least 99% of attempts");
  }

  header("12. Three kits powered up together, 20% loss, no signal-strength limit, 200 seeds");
  {
    int all = 0, mutual = 0;
    for (uint32_t seed = 1; seed <= 200; seed++) {
      Sim s(seed);
      s.loss = 0.20;
      for (int k = 0; k < 3; k++) {
        s.add("switch", ROLE_SWITCH, 10 + k, k * 0.5);
        s.add("sensor", ROLE_SENSOR, 10 + k, k * 0.5 + 0.2);
      }
      s.boot_all();
      s.run(120000);
      int n = 0;
      for (auto &nd : s.nodes) n += nd.flash != 0;
      if (n == 6) all++;
      if (s.all_mutual()) mutual++;
    }
    std::printf("    all six paired %d/200, every pairing mutual %d/200\n", all, mutual);
    check(mutual == 200, "pairings are always mutual");
    check(all == 200, "every node ends up paired");
  }

  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
