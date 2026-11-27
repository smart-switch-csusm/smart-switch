#pragma once
// Bathroom fan decision logic.
//
// Pure C++ with no ESPHome dependencies. The firmware includes this file
// (esphome: includes:) and the scenario simulator (test/sim_fan.cpp) compiles the
// exact same file, so what is tested is what ships.
//
// Shower detection works on ABSOLUTE humidity (grams of water per m^3), which a
// moisture source raises at the same rate whatever the room temperature. The hard
// limits work on RELATIVE humidity, which is what the 60% / 50% guidance refers to.

#include <cmath>
#include <cstdint>
#include <cstring>

namespace fan_logic {

// Saturation vapour pressure over water, hPa (Magnus formula, 17.62 / 243.12 constants).
inline float saturation_vapor_pressure_hpa(float t_c) { return 6.112f * expf(17.62f * t_c / (243.12f + t_c)); }

// Absolute humidity in g/m^3 from temperature (deg C) and relative humidity (%).
inline float absolute_humidity(float t_c, float rh) {
  if (std::isnan(t_c) || std::isnan(rh)) return NAN;
  return 216.7f * (rh / 100.0f) * saturation_vapor_pressure_hpa(t_c) / (273.15f + t_c);
}

struct Params {
  // Shower trigger (absolute humidity)
  float ah_rise_rate = 0.15f;         // g/m^3 per minute that counts as a moisture source
  float ah_min_excess = 0.7f;         // g/m^3 above the learned baseline, required with the rise
  float ah_off_excess = 0.35f;        // fan may stop once within this of baseline
  float ah_calm_rate = 0.04f;         // |rate| below this = calm, so the baseline may learn
  float baseline_alpha_up = 0.002f;   // per 10 s tick: ~83 min to follow a rise (weather, season)
  float baseline_alpha_down = 0.02f;  // per 10 s tick: ~8 min to follow a fall (recovers from a high start)
  bool learn_down_always = false;     // follow a FALL even when the room isn't calm or the fan is on
                                      // (a baseline that is too high never blocks this)
  // Hard limits (relative humidity)
  float rh_on_abs = 60.0f;            // always run above this
  float rh_off_abs = 50.0f;           // never stop normally while above this
  // Timing
  uint32_t min_cycle_ms = 180000;     // 3 min minimum between fan changes for the shower trigger / normal off
  uint32_t abs_retry_ms = 600000;     // 10 min after any off before the RH ceiling may restart the fan
  uint32_t max_run_ms = 900000;         // 15 min cap on ceiling-started and manual runs
  uint32_t max_shower_run_ms = 1800000; // 30 min safety cap on shower-started runs; they
                                        // normally end on "dry" (a 15 min cap cut long showers short)
};

enum class Action : uint8_t { NONE, TURN_ON, TURN_OFF };

class FanLogic {
 public:
  Params p;
  float baseline = NAN;      // learned normal absolute humidity, g/m^3
  float excess = NAN;        // current absolute humidity minus baseline
  const char *reason = "starting";

  // Call once per sensor tick (every 10 s).
  //   rh            relative humidity, %
  //   ah            absolute humidity, g/m^3
  //   ah_rate       d(ah)/dt, g/m^3 per minute
  //   running       is the fan relay on
  //   manual_active is the manual-override window running (user pressed the button)
  //   fan_changed_ms millis() of the last fan on/off change (any cause)
  Action step(uint32_t now_ms, float rh, float ah, float ah_rate, bool running, bool manual_active,
              uint32_t fan_changed_ms) {
    if (std::isnan(rh) || std::isnan(ah) || std::isnan(ah_rate)) {
      this->reason = "no data";  // sensor dropout: hold the current state
      return Action::NONE;
    }

    // Learn the room's normal level only while calm and the fan is off.
    if (std::isnan(this->baseline)) this->baseline = ah;
    if (ah < this->baseline && this->p.learn_down_always) {
      this->baseline += this->p.baseline_alpha_down * (ah - this->baseline);
    } else if (!running && fabsf(ah_rate) < this->p.ah_calm_rate) {
      const float a = ah < this->baseline ? this->p.baseline_alpha_down : this->p.baseline_alpha_up;
      this->baseline += a * (ah - this->baseline);
    }
    this->excess = ah - this->baseline;

    if (manual_active) {
      this->reason = "manual";
      if (running) this->on_reason_ = "manual";  // a button ON is a manual run (15 min cap)
      return Action::NONE;
    }

    const uint32_t since = now_ms - fan_changed_ms;  // unsigned: rollover-safe

    if (!running) {
      const bool shower = ah_rate > this->p.ah_rise_rate && this->excess > this->p.ah_min_excess;
      const bool ceiling = rh > this->p.rh_on_abs;
      if (shower && since > this->p.min_cycle_ms) {
        this->on_reason_ = "shower";
        this->reason = this->on_reason_;
        return Action::TURN_ON;
      }
      if (ceiling && since > this->p.abs_retry_ms) {
        this->on_reason_ = "ceiling";
        this->reason = this->on_reason_;
        return Action::TURN_ON;
      }
      this->reason = (shower || ceiling) ? "waiting" : "idle";
      return Action::NONE;
    }

    const bool shower_run = std::strcmp(this->on_reason_, "shower") == 0;
    if (since > (shower_run ? this->p.max_shower_run_ms : this->p.max_run_ms)) {
      this->reason = "cap";
      return Action::TURN_OFF;
    }
    // "Not rising" uses the calm threshold rather than <= 0, so sensor noise around zero
    // cannot hold the fan on.
    if (since > this->p.min_cycle_ms && this->excess < this->p.ah_off_excess && rh < this->p.rh_off_abs &&
        ah_rate < this->p.ah_calm_rate) {
      this->reason = "dry";
      return Action::TURN_OFF;
    }
    this->reason = this->on_reason_;
    return Action::NONE;
  }

 private:
  const char *on_reason_ = "manual";
};

// The firmware's single controller instance. (ESPHome declares `globals:` before it
// pulls in `includes:`, so a FanLogic global would not compile; lambdas run after the
// include and can use this instead.)
inline FanLogic &controller() {
  static FanLogic instance;
  return instance;
}

}  // namespace fan_logic
