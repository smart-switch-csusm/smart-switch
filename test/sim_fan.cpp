// Scenario simulator for the bathroom fan logic.
//
// Drives the SAME code the firmware runs (components/smart_switch/fan_logic.h and the rate_of_change
// slope estimator) through a simple physical model of a bathroom, then checks the
// fan's behaviour against acceptance criteria.
//
// Build & run:
//   g++ -std=c++17 -O2 -I../components/smart_switch -Ithird_party sim_fan.cpp -o sim_fan && ./sim_fan
//   ./sim_fan trace <scenario#>      prints a minute-by-minute trace of one scenario
//   ./sim_fan telemetry <scenario#>  prints the run as firmware telemetry lines (Replay log file in sensor-plot.html)
//
// MODEL ASSUMPTIONS (illustrative; replace with values measured from your logs):
//   bathroom 8 m^3, natural air exchange 1/h, fan 50 CFM (1.42 m^3/min)
//   normal shower adds 3 g/min of vapour and heats the room 0.15 C/min
//   walls pull room temperature back toward the house with a 15 min time constant
//   vapour above saturation condenses (RH capped at 100%)
//   sensor: first-order lag 8 s, noise 0.1 %RH and 0.02 C, sampled every 10 s

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "fan_logic.h"
#include "slope.h"

using fan_logic::absolute_humidity;
using fan_logic::Action;

// ---------------- the previous RH-based logic, for comparison ----------------
struct OldRhLogic {
  float baseline = NAN;
  Action step(uint32_t now, float rh, float rh_rate, bool running, bool manual, uint32_t changed) {
    if (std::isnan(rh) || std::isnan(rh_rate)) return Action::NONE;
    if (std::isnan(baseline)) baseline = rh;
    if (!running && fabsf(rh_rate) < 0.2f) baseline += 0.002f * (rh - baseline);
    if (manual) return Action::NONE;
    float excess = rh - baseline;
    uint32_t since = now - changed;
    if (!running) {
      if ((rh_rate > 0.8f && excess > 4.0f && since > 180000) || (rh > 60.0f && since > 600000)) return Action::TURN_ON;
      return Action::NONE;
    }
    if (since > 900000) return Action::TURN_OFF;
    if (since > 180000 && excess < 2.0f && rh < 50.0f && rh_rate <= 0.0f) return Action::TURN_OFF;
    return Action::NONE;
  }
};

// ---------------- scenario description ----------------
struct Shower {
  double start_min, dur_min, vapor_g_per_min, heat_c_per_min;
};
struct Press {
  double at_min;
  bool turn_on;
};
struct Scenario {
  std::string name;
  double minutes;
  std::function<double(double)> house_t;   // house temperature vs time (min)
  std::function<double(double)> house_rh;  // house RH vs time (min)
  std::vector<Shower> showers;
  std::vector<Press> presses;
  std::vector<std::pair<double, double>> dropouts;  // sensor returns NaN in [a, b) minutes
  std::vector<std::pair<double, double>> doors;     // door open (extra 1 air change/min) in [a, b) minutes
  double start_t_offset = 0, start_ah_offset = 0;   // room state at boot relative to the house
  bool use_old_logic = false;
};

struct Event {
  double t_min;
  bool on;
  std::string reason;
};
struct Result {
  std::vector<Event> events;
  double peak_rh = 0;
  double fan_on_minutes = 0;
  std::vector<double> t, rh, ah, rate, base, temp;
  std::vector<int> fan;
  std::vector<std::string> why, state;
  std::vector<int> manual;
};

static constexpr double V = 8.0;              // m^3
static constexpr double K_NAT = 1.0 / 60.0;   // air changes per minute (1/h)
static constexpr double K_FAN = 1.42 / V;     // 50 CFM
static constexpr double K_WALL = 1.0 / 15.0;  // thermal relaxation, per minute
static uint32_t override_ms = 60000;  // manual override window (bench setting; SIM_OVERRIDE_S to change)

Result run(const Scenario &s, uint32_t seed = 1) {
  Result r;
  std::mt19937 rng(seed);
  std::normal_distribution<double> n_rh(0, 0.1), n_t(0, 0.02);

  double T = s.house_t(0) + s.start_t_offset;
  double AH = absolute_humidity(s.house_t(0), s.house_rh(0)) + s.start_ah_offset;
  double sens_rh = NAN, sens_t = T;

  esphome::rate_of_change::SlopeEstimator est_ah, est_rh;
  est_ah.configure(12, 4);
  est_rh.configure(12, 4);
  fan_logic::FanLogic logic;
  // experiment switches: SIM_RH_ON=none / SIM_RH_OFF=none disable a hard limit,
  // SIM_LEARN_DOWN=1 lets the baseline follow any fall
  if (const char *e = std::getenv("SIM_RH_ON")) logic.p.rh_on_abs = std::strcmp(e, "none") == 0 ? 1e9f : std::atof(e);
  if (const char *e = std::getenv("SIM_RH_OFF")) logic.p.rh_off_abs = std::strcmp(e, "none") == 0 ? 1e9f : std::atof(e);
  if (std::getenv("SIM_LEARN_DOWN")) logic.p.learn_down_always = true;
  if (const char *e = std::getenv("SIM_OVERRIDE_S")) override_ms = 1000u * std::atoi(e);
  OldRhLogic old;

  bool fan = false;
  uint32_t fan_changed = 0, override_until = 0;
  float last_ah_rate = NAN, last_rh_rate = NAN;
  size_t next_press = 0;

  auto set_fan = [&](bool on, uint32_t now, const std::string &why) {
    if (on == fan) return;  // ESPHome only fires on_turn_on/off on a real change
    fan = on;
    fan_changed = now;
    r.events.push_back({now / 60000.0, on, why});
  };

  const int total_s = static_cast<int>(s.minutes * 60);
  for (int sec = 0; sec <= total_s; sec++) {
    const double tm = sec / 60.0, dt = 1.0 / 60.0;
    const double Th = s.house_t(tm), AHh = absolute_humidity(Th, s.house_rh(tm));
    double src = 0, heat = 0;
    for (auto &sh : s.showers)
      if (tm >= sh.start_min && tm < sh.start_min + sh.dur_min) {
        src += sh.vapor_g_per_min / V;
        heat += sh.heat_c_per_min;
      }
    double k = K_NAT + (fan ? K_FAN : 0);
    for (auto &d : s.doors)
      if (tm >= d.first && tm < d.second) k += 1.0;
    AH += (src - k * (AH - AHh)) * dt;
    T += (heat - (k + K_WALL) * (T - Th)) * dt;
    const double sat = absolute_humidity(T, 100.0);
    if (AH > sat) AH = sat;  // condensation
    const double rh_true = 100.0 * AH / sat;
    if (std::isnan(sens_rh)) sens_rh = rh_true;
    sens_rh += (rh_true - sens_rh) * (1.0 / 8.0);
    sens_t += (T - sens_t) * (1.0 / 8.0);
    if (fan) r.fan_on_minutes += dt;
    r.peak_rh = std::max(r.peak_rh, rh_true);

    if (sec % 10 != 0) continue;  // sensor tick
    const uint32_t now = static_cast<uint32_t>(sec) * 1000u;

    while (next_press < s.presses.size() && s.presses[next_press].at_min <= tm) {
      // button press: switch node sends a command, sensor node starts the override window
      set_fan(s.presses[next_press].turn_on, now, s.presses[next_press].turn_on ? "button on" : "button off");
      override_until = now + override_ms;
      next_press++;
    }

    bool dropout = false;
    for (auto &d : s.dropouts)
      if (tm >= d.first && tm < d.second) dropout = true;
    const float rh_m = dropout ? NAN : static_cast<float>(sens_rh + n_rh(rng));
    const float t_m = dropout ? NAN : static_cast<float>(sens_t + n_t(rng));
    const float ah_m = absolute_humidity(t_m, rh_m);
    // rate_of_change publishes nothing on NaN, so the sensor keeps its last value
    float v = est_ah.add(now, ah_m);
    if (!std::isnan(v)) last_ah_rate = v * 60.0f;
    v = est_rh.add(now, rh_m);
    if (!std::isnan(v)) last_rh_rate = v * 60.0f;

    const bool manual = now < override_until;
    Action a;
    std::string why;
    if (s.use_old_logic) {
      a = old.step(now, rh_m, last_rh_rate, fan, manual, fan_changed);
      why = "old-rh";
    } else {
      a = logic.step(now, rh_m, ah_m, last_ah_rate, fan, manual, fan_changed);
      why = logic.reason;
    }
    if (a == Action::TURN_ON) set_fan(true, now, why);
    if (a == Action::TURN_OFF) set_fan(false, now, why);

    r.t.push_back(tm);
    r.rh.push_back(rh_m);
    r.ah.push_back(ah_m);
    r.rate.push_back(last_ah_rate);
    r.base.push_back(logic.baseline);
    r.temp.push_back(t_m);
    r.fan.push_back(fan);
    r.why.push_back(s.use_old_logic ? std::string("old-rh") : std::string(logic.reason));
    r.state.push_back(fan_logic::state_name(logic.state));
    r.manual.push_back(manual);
  }
  return r;
}

// ---------------- helpers for checks ----------------
static const Event *first_on_after(const Result &r, double t) {
  for (auto &e : r.events)
    if (e.on && e.t_min >= t) return &e;
  return nullptr;
}
static const Event *first_off_after(const Result &r, double t) {
  for (auto &e : r.events)
    if (!e.on && e.t_min >= t) return &e;
  return nullptr;
}
static int count_on(const Result &r, double a, double b) {
  int n = 0;
  for (auto &e : r.events)
    if (e.on && e.t_min >= a && e.t_min < b) n++;
  return n;
}
static double rh_at(const Result &r, double t) {
  for (size_t i = 0; i < r.t.size(); i++)
    if (r.t[i] >= t) return r.rh[i];
  return NAN;
}

static int g_fail = 0, g_pass = 0;
static uint32_t g_seed = 1;
static void check(bool ok, const char *what) {
  std::printf("    [%s] %s\n", ok ? "PASS" : "FAIL", what);
  (ok ? g_pass : g_fail)++;
}

static void print_events(const Result &r) {
  std::printf("    fan events:");
  if (r.events.empty()) std::printf(" none");
  for (auto &e : r.events) std::printf("  %s@%.1fm(%s)", e.on ? "ON" : "OFF", e.t_min, e.reason.c_str());
  std::printf("\n    peak room RH %.0f%%, fan ran %.0f min total\n", r.peak_rh, r.fan_on_minutes);
}

int main(int argc, char **argv) {
  const Shower normal{30, 10, 3.0, 0.15};
  std::vector<Scenario> sc;

  sc.push_back({"1. Winter: heated house 20C / 30%, 10-min shower", 120, [](double) { return 20.0; },
                [](double) { return 30.0; }, {normal}});
  sc.push_back({"2. Spring/fall: 21C / 45%, 10-min shower", 120, [](double) { return 21.0; },
                [](double) { return 45.0; }, {normal}});
  sc.push_back({"3. Summer with A/C: 24C / 50%, 10-min shower", 120, [](double) { return 24.0; },
                [](double) { return 50.0; }, {normal}});
  sc.push_back({"4. Humid summer: 25C / 56%, 10-min shower", 120, [](double) { return 25.0; },
                [](double) { return 56.0; }, {normal}});
  sc.push_back({"5. Hot shower, heats room 0.4C/min (AH logic)", 120, [](double) { return 20.0; },
                [](double) { return 45.0; }, {{30, 10, 2.0, 0.4}}});
  {
    Scenario s = sc.back();
    s.name = "5b. Same hot shower with the OLD RH-rate logic";
    s.use_old_logic = true;
    sc.push_back(s);
  }
  sc.push_back({"6. Weather drift, no shower: 22C, RH 40% -> 58% over 4 h", 300, [](double) { return 22.0; },
                [](double t) { return 40.0 + 18.0 * std::min(1.0, t / 240.0); }, {}});
  sc.push_back({"7. Humid day, no shower: house sits at 63%", 180, [](double) { return 25.0; },
                [](double) { return 63.0; }, {}});
  sc.push_back({"8. Manual ON in a calm, dry room", 60, [](double) { return 21.0; }, [](double) { return 40.0; },
                {}, {{20, true}}});
  sc.push_back({"9. Manual OFF during a shower", 120, [](double) { return 21.0; }, [](double) { return 45.0; },
                {{30, 15, 3.0, 0.15}}, {{36, false}}});
  {
    Scenario s{"10. Boot right after a shower (room starts wet), next shower 60 min later", 150,
               [](double) { return 21.0; }, [](double) { return 40.0; }, {{75, 10, 3.0, 0.15}}};
    s.start_ah_offset = 6.0;
    s.start_t_offset = 2.0;
    sc.push_back(s);
  }
  sc.push_back({"11. Sensor dropout (2 min of NaN) mid-shower", 120, [](double) { return 21.0; },
                [](double) { return 45.0; }, {normal}, {}, {{34, 36}}});
  sc.push_back({"12. Two showers 25 min apart", 150, [](double) { return 21.0; }, [](double) { return 45.0; },
                {{30, 10, 3.0, 0.15}, {65, 10, 3.0, 0.15}}});
  sc.push_back({"13. Light shower: 1.5 g/min (half the moisture), 21C / 45%", 120, [](double) { return 21.0; },
                [](double) { return 45.0; }, {{30, 10, 1.5, 0.1}}});

  sc.push_back({"14. Heavy steamy shower: 10 g/min for 12 min, 21C / 45%", 120, [](double) { return 21.0; },
                [](double) { return 45.0; }, {{30, 12, 10.0, 0.25}}});

  sc.push_back({"15. Long shower: 20 min, 21C / 45%", 120, [](double) { return 21.0; },
                [](double) { return 45.0; }, {{30, 20, 4.0, 0.15}}});

  sc.push_back({"16. Slow moisture source (wet towels/laundry): 0.4 g/min for 3 h, 21C / 45%", 240,
                [](double) { return 21.0; }, [](double) { return 45.0; }, {{30, 180, 0.4, 0.0}}});

  sc.push_back({"17. Very long shower: 45 min (the old 30-min cap would cut it), 21C / 45%", 150,
                [](double) { return 21.0; }, [](double) { return 45.0; }, {{30, 45, 3.0, 0.1}}});
  {
    Scenario s{"18. Door opened for 1 min in the middle of a 15-min shower", 120, [](double) { return 21.0; },
               [](double) { return 45.0; }, {{30, 15, 3.0, 0.15}}};
    s.doors = {{38, 39}};
    sc.push_back(s);
  }
  sc.push_back({"19. Sensor unplugged mid-shower (no data from minute 35 on)", 90, [](double) { return 21.0; },
                [](double) { return 45.0; }, {normal}, {}, {{35, 1000}}});
  sc.push_back({"20. Humid summer day 25C / 63% with a 10-min shower", 180, [](double) { return 25.0; },
                [](double) { return 63.0; }, {{60, 10, 3.0, 0.15}}});
  sc.push_back({"21. House air turns humid during the shower (40% -> 55% at minute 25): room settles above the old baseline",
                150, [](double) { return 21.0; }, [](double t) { return t < 25 ? 40.0 : 55.0; }, {{30, 10, 3.0, 0.15}}});

  if (argc == 3 && std::strcmp(argv[1], "telemetry") == 0) {
    // prints the run in the firmware's telemetry format, for replaying into sensor-plot.html
    int idx = std::atoi(argv[2]);
    if (idx < 0 || idx >= (int) sc.size()) return 1;
    Result r = run(sc[idx]);
    for (size_t i = 0; i < r.t.size(); i++)
      std::printf("[I][data:000]: RH=%.1f T=%.2f AH=%.2f rate=%.3f base=%.2f excess=%.2f fan=%d override=%d state=%s why=%s\n",
                  r.rh[i], r.temp[i], r.ah[i], r.rate[i], r.base[i], r.ah[i] - r.base[i], r.fan[i], r.manual[i],
                  r.state[i].c_str(), r.why[i].c_str());
    return 0;
  }

  if (argc == 3 && std::strcmp(argv[1], "trace") == 0) {
    int idx = std::atoi(argv[2]);
    if (idx < 0 || idx >= (int) sc.size()) return 1;
    Result r = run(sc[idx]);
    std::printf("%s\nmin    RH%%    T     AH   rate   base  fan state   why\n", sc[idx].name.c_str());
    for (size_t i = 0; i < r.t.size(); i += 6)
      std::printf("%5.1f %5.1f %5.2f %5.2f %6.3f %5.2f  %d  %-7s %s\n", r.t[i], r.rh[i], r.temp[i], r.ah[i],
                  r.rate[i], r.base[i], r.fan[i], r.state[i].c_str(), r.why[i].c_str());
    return 0;
  }

  if (const char *e = std::getenv("SIM_SEED")) g_seed = static_cast<uint32_t>(std::atoi(e));
  std::printf("Fan logic scenario tests (model assumptions in the file header), noise seed %u\n\n", g_seed);
  for (size_t i = 0; i < sc.size(); i++) {
    const Scenario &s = sc[i];
    Result r = run(s, g_seed);
    std::printf("%s\n", s.name.c_str());
    print_events(r);
    const Event *on, *off;
    double sh_end = 0;
    for (auto &x : s.showers) sh_end = std::max(sh_end, x.start_min + x.dur_min);
    auto off_minutes = [&](double a, double b) {  // minutes the fan was off in [a, b)
      double m = 0;
      for (size_t k = 0; k < r.t.size(); k++)
        if (r.t[k] >= a && r.t[k] < b && !r.fan[k]) m += 10.0 / 60.0;
      return m;
    };
    auto normal_end = [&](const Event *e) {
      return e && (e->reason == "dry" || e->reason == "settled");
    };
    switch (i) {
      case 0: case 1: case 2: case 3: case 4: case 15: case 17: {
        double st = s.showers[0].start_min;
        on = first_on_after(r, st);
        check(on && on->t_min - st <= 4.0, "fan starts within 4 min of the shower starting");
        check(on && on->reason == "shower", "started by the shower logic");
        check(count_on(r, 0, st - 0.1) == 0, "no fan before the shower");
        check(on && off_minutes(on->t_min + 0.2, sh_end) < 0.2, "fan stays on for the whole shower");
        off = first_off_after(r, sh_end);
        check(normal_end(off), "fan stops by itself (dry/settled), not by a timer");
        if (off) {
          std::printf("    ran %.1f min after the shower ended, ended by '%s'\n", off->t_min - sh_end,
                      off->reason.c_str());
          check(off->t_min - sh_end >= 2.0 && off->t_min - sh_end <= 25.0,
                "keeps venting after the shower, stops within 25 min of it ending");
        }
        if (i == 4) {
          double rh_shower_end = rh_at(r, 40), rh_start = rh_at(r, 29);
          std::printf("    RH moved only %+.1f points during the hot shower\n", rh_shower_end - rh_start);
        }
        break;
      }
      case 5: {
        on = first_on_after(r, 30);
        std::printf("    old logic first ON: %s\n",
                    on ? (std::to_string(on->t_min - 30).substr(0, 4) + " min after shower start").c_str() : "never");
        check(!on || on->t_min - 30 > 4.0, "(expected) old RH logic is late or misses the hot shower");
        break;
      }
      case 6:
        check(r.events.empty(), "slow weather drift never starts the fan");
        break;
      case 7: {
        int starts = count_on(r, 0, 180);
        bool backed_off = false;
        for (auto &e : r.events) if (!e.on && e.reason == "no effect") backed_off = true;
        std::printf("    fan starts in 3 h: %d, duty %.0f%%\n", starts, 100.0 * r.fan_on_minutes / 180.0);
        check(starts > 0, "RH > 60% ceiling tries the fan");
        check(backed_off, "ceiling backs off when venting has no effect (incoming air just as humid)");
        check(r.fan_on_minutes / 180.0 <= 0.25, "duty cycle stays low (<= 25%) on a humid day");
        break;
      }
      case 8:
        off = first_off_after(r, 20.01);
        check(off && off->t_min - 20 >= 3.0 && off->t_min - 20 <= 4.0,
              "manual ON lasts the 3-min minimum, then returns to automatic and stops");
        break;
      case 9: {
        const Event *e_off = first_off_after(r, 36);
        const Event *again = first_on_after(r, 36.01);
        check(e_off && e_off->reason == "button off", "button turns the fan off immediately");
        check(again && again->t_min - 36 >= 3.0, "automatic restart waits at least the 3-min minimum");
        check(again && again->t_min - 36 <= 6.0, "fan comes back while the shower is still running");
        break;
      }
      case 10:
        on = first_on_after(r, 75);
        check(on && on->t_min - 75 <= 4.0, "next shower still detected (baseline recovered from the wet boot)");
        break;
      case 11:
        on = first_on_after(r, 30);
        check(on && on->t_min - 30 <= 4.0, "shower still detected around the dropout");
        off = on ? first_off_after(r, on->t_min) : nullptr;
        check(off == nullptr || off->t_min > 40.0, "short dropout does not switch the fan off");
        break;
      case 12:
        check(first_on_after(r, 30) && first_on_after(r, 30)->t_min < 34, "first shower detected");
        on = first_on_after(r, 65);
        check(on && on->t_min - 65 <= 4.0, "second shower detected (or fan still on)");
        check(on && off_minutes(on->t_min + 0.2, 75) < 0.2, "fan stays on for the whole second shower");
        break;
      case 13:
        on = first_on_after(r, 30);
        check(on && on->t_min - 30 <= 6.0, "light shower detected within 6 min");
        off = on ? first_off_after(r, on->t_min) : nullptr;
        check(normal_end(off), "light shower run ends by itself");
        break;
      case 14: {
        on = first_on_after(r, 30);
        check(on && on->t_min - 30 <= 3.0, "heavy shower detected within 3 min");
        double wet_off = 0;
        for (size_t k = 0; k < r.t.size(); k++)
          if (on && r.t[k] > on->t_min && !r.fan[k] && r.rh[k] > 60.0) wet_off += 10.0 / 60.0;
        std::printf("    minutes with RH > 60%% and the fan OFF after the shower began: %.1f\n", wet_off);
        check(wet_off < 1.0, "fan never sits off while the room is above 60% RH");
        break;
      }
      case 16: {
        double run = 0, longest = 0;
        for (size_t k = 0; k < r.t.size(); k++) {
          run = r.rh[k] > 60.0 ? run + 10.0 / 60.0 : 0;
          longest = std::max(longest, run);
        }
        std::printf("    longest stretch above 60%% RH: %.0f min, fan ran %.0f min\n", longest, r.fan_on_minutes);
        check(longest <= 15.0, "room never stays above 60% RH for more than 15 min");
        break;
      }
      case 18: {
        on = first_on_after(r, 30);
        check(on && on->t_min - 30 <= 4.0, "shower detected");
        check(on && off_minutes(on->t_min + 0.2, 45) < 0.2, "door draft does not stop the fan mid-shower");
        off = first_off_after(r, 45);
        check(normal_end(off), "fan stops by itself after the shower");
        break;
      }
      case 19: {
        off = first_off_after(r, 35);
        check(off && off->reason == "sensor lost", "fan switched off because the sensor is gone");
        check(off && off->t_min - 35 <= 6.0, "within 6 min of losing the sensor");
        break;
      }
      case 21: {
        on = first_on_after(r, 30);
        check(on && on->t_min - 30 <= 4.0, "shower detected");
        check(on && off_minutes(on->t_min + 0.2, 40) < 0.2, "fan stays on for the whole shower");
        off = first_off_after(r, 40);
        check(normal_end(off), "fan stops by itself once the room reaches its new steady state");
        if (off) {
          std::printf("    ran %.1f min after the shower ended, ended by '%s'\n", off->t_min - 40, off->reason.c_str());
          check(off->t_min - 40 <= 25.0, "stops within 25 min of the shower ending");
        }
        break;
      }
      case 20: {
        on = first_on_after(r, 60);
        check(on && on->t_min - 60 <= 4.0 && on->reason == "shower", "shower detected on a humid day");
        check(on && off_minutes(on->t_min + 0.2, 70) < 0.2, "fan stays on for the whole shower");
        std::printf("    duty over 3 h: %.0f%%\n", 100.0 * r.fan_on_minutes / 180.0);
        check(r.fan_on_minutes / 180.0 <= 0.35, "fan does not run all day on a humid day");
        break;
      }
    }
    std::printf("\n");
  }
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
