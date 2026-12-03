#pragma once
// Bathroom fan decision logic: a shower state machine driven by the least-squares
// slope of absolute humidity, with an RH ceiling as a separate safety layer.
//
// Pure C++ with no ESPHome dependencies. The firmware includes this file
// (smart_switch component) and the scenario simulator (test/sim_fan.cpp) compiles the
// exact same file, so what is tested is what ships.
//
//            rate > rise AND excess > min_excess
//   IDLE  ─────────────────────────────────────────▶  SHOWER   (fan on, no time limit)
//    ▲                                                  │  ▲
//    │ dry (excess < off_excess)                        │  │ rate > rise again
//    │ or settled (|rate| < calm for settle_hold)       ▼  │ (second shower / false end)
//    └──────────────────────────────────────────────  PURGE    (fan on: shower is off,
//                                                     rate < -end_rate held end_hold)
//
// Nothing in that loop is time-based. Timers exist only as protection:
//   min_cycle_ms   minimum time between fan changes (no relay chatter)
//   fault_cap_ms   safety cap on any single run (stuck/failed sensor)
//   sensor_lost_ms fan off if the sensor returns no data for this long
//
// Events (showers) are found on ABSOLUTE humidity, which rises at the same rate for the
// same moisture whatever the room temperature. The ceiling works on RELATIVE humidity,
// because mold responds to sustained RH at surfaces (EPA: keep below 60%). The ceiling
// is a condition check, not an event, and it uses the slope to back off when venting
// cannot help (humid incoming air).

#include <cmath>
#include <cstdint>

namespace fan_logic {

// Saturation vapour pressure over water, hPa (Magnus formula, 17.62 / 243.12 constants).
inline float saturation_vapor_pressure_hpa(float t_c) { return 6.112f * expf(17.62f * t_c / (243.12f + t_c)); }

// Absolute humidity in g/m^3 from temperature (deg C) and relative humidity (%).
inline float absolute_humidity(float t_c, float rh) {
  if (std::isnan(t_c) || std::isnan(rh)) return NAN;
  return 216.7f * (rh / 100.0f) * saturation_vapor_pressure_hpa(t_c) / (273.15f + t_c);
}

struct Params {
  // ---- Shower state machine (absolute humidity, g/m^3 and g/m^3 per minute) ----
  float ah_rise_rate = 0.15f;         // IDLE -> SHOWER: slope that counts as a moisture source
  float ah_min_excess = 0.7f;         //   ...together with this much above the learned baseline
  float ah_end_rate = 0.10f;          // SHOWER -> PURGE: slope below -end_rate ...
  uint32_t end_hold_ms = 60000;       //   ...held this long (door drafts are shorter)
  float ah_calm_rate = 0.04f;         // |slope| below this = flat / steady state
  uint32_t settle_hold_ms = 180000;   // PURGE -> IDLE: flat for this long = room is back at ambient
  float ah_off_excess = 0.35f;        // PURGE -> IDLE early: this close to baseline = dry
  // Baseline (the room's learned normal AH; adapts to season and weather)
  float baseline_alpha_up = 0.002f;   // per 10 s tick: ~83 min to follow a rise (only while IDLE, fan off, flat)
  float baseline_alpha_down = 0.02f;  // per 10 s tick: ~8 min to follow a fall
  bool learn_down_always = false;     // follow a FALL in any state (a baseline that is too high never blocks this)

  // ---- RH ceiling (safety layer, only while IDLE) ----
  float rh_on_abs = 60.0f;            // fan on when RH stays above this ... (set 101 to disable)
  uint32_t ceil_hold_ms = 600000;     //   ...for this long (10 min)
  float rh_off_abs = 55.0f;           // ceiling run ends once RH is below this
  uint32_t abs_retry_ms = 1800000;    // after a "no effect" stop (slope stayed flat), wait 30 min to retry

  // ---- Protection timers ----
  uint32_t min_cycle_ms = 180000;     // 3 min minimum between fan changes
  uint32_t fault_cap_ms = 5400000;    // 90 min safety cap on any one run (never reached in normal use)
  uint32_t sensor_lost_ms = 300000;   // 5 min without valid data -> fan off

  // Deprecated: the old time caps. Kept so older YAML files still compile; ignored.
  uint32_t max_run_ms = 0;
  uint32_t max_shower_run_ms = 0;
};

enum class Action : uint8_t { NONE, TURN_ON, TURN_OFF };
enum class State : uint8_t { IDLE, SHOWER, PURGE, CEILING };

inline const char *state_name(State s) {
  switch (s) {
    case State::SHOWER: return "shower";
    case State::PURGE: return "purge";
    case State::CEILING: return "ceiling";
    default: return "idle";
  }
}

class FanLogic {
 public:
  Params p;
  State state = State::IDLE;
  float baseline = NAN;      // learned normal absolute humidity, g/m^3
  float excess = NAN;        // current absolute humidity minus baseline
  const char *reason = "starting";

  // Call once per sensor tick (every 10 s).
  //   rh             relative humidity, %
  //   ah             absolute humidity, g/m^3
  //   ah_rate        d(ah)/dt from the least-squares slope, g/m^3 per minute
  //   running        is the fan relay on
  //   manual_active  is the manual-override window running (user pressed the button)
  //   fan_changed_ms millis() of the last fan on/off change (any cause)
  Action step(uint32_t now, float rh, float ah, float ah_rate, bool running, bool manual_active,
              uint32_t fan_changed_ms) {
    const uint32_t since = now - fan_changed_ms;  // unsigned: rollover-safe

    // ---- sensor health ----
    if (std::isnan(rh) || std::isnan(ah) || std::isnan(ah_rate)) {
      if (this->have_data_ && now - this->last_data_ms_ >= this->p.sensor_lost_ms) {
        this->state = State::IDLE;
        this->reason = "sensor lost";
        return running && !manual_active ? Action::TURN_OFF : Action::NONE;
      }
      this->reason = "no data";  // short dropout: hold the current state
      return Action::NONE;
    }
    this->have_data_ = true;
    this->last_data_ms_ = now;

    // ---- baseline ----
    if (std::isnan(this->baseline)) this->baseline = ah;
    if (ah < this->baseline && this->p.learn_down_always) {
      this->baseline += this->p.baseline_alpha_down * (ah - this->baseline);
    } else if (this->state == State::IDLE && !running && fabsf(ah_rate) < this->p.ah_calm_rate) {
      const float a = ah < this->baseline ? this->p.baseline_alpha_down : this->p.baseline_alpha_up;
      this->baseline += a * (ah - this->baseline);
    }
    this->excess = ah - this->baseline;

    // ---- hold timers (how long each slope / RH condition has been true) ----
    const bool flat = fabsf(ah_rate) < this->p.ah_calm_rate;
    const bool falling = ah_rate < -this->p.ah_end_rate;
    const bool above = rh > this->p.rh_on_abs;
    const uint32_t flat_for = hold(this->flat_, this->flat_since_, flat, now);
    const uint32_t fall_for = hold(this->fall_, this->fall_since_, falling, now);
    const uint32_t above_for = hold(this->above_, this->above_since_, above, now);
    const bool rising = ah_rate > this->p.ah_rise_rate && this->excess > this->p.ah_min_excess;

    // ---- shower state machine: follows the room whatever the fan is doing ----
    const char *finished = nullptr;  // set when a shower cycle completes this tick
    switch (this->state) {
      case State::IDLE:
      case State::CEILING:
        if (rising) this->state = State::SHOWER;
        break;
      case State::SHOWER:
        if (fall_for >= this->p.end_hold_ms) {
          this->state = State::PURGE;  // shower is off; keep venting
        } else if (this->excess < this->p.ah_off_excess && flat) {
          this->state = State::IDLE;   // light shower whose end was too gentle to see: room is dry
          finished = "dry";
        }
        break;
      case State::PURGE:
        if (ah_rate > this->p.ah_rise_rate) {
          this->state = State::SHOWER;  // water back on (second shower, or the end was a false alarm)
        } else if (this->excess < this->p.ah_off_excess) {
          this->state = State::IDLE;
          finished = "dry";
        } else if (flat_for >= this->p.settle_hold_ms) {
          this->state = State::IDLE;    // new steady state = today's ambient
          finished = "settled";
        }
        break;
    }

    if (manual_active) {
      this->reason = "manual";
      return Action::NONE;
    }

    // ---- safety cap (fault protection only) ----
    if (running && since >= this->p.fault_cap_ms) {
      this->state = State::IDLE;
      this->reason = "safety cap";
      return Action::TURN_OFF;
    }

    switch (this->state) {
      case State::SHOWER:
      case State::PURGE:
        this->reason = state_name(this->state);
        if (running) return Action::NONE;
        if (since >= this->p.min_cycle_ms) return Action::TURN_ON;
        this->reason = "waiting";
        return Action::NONE;

      case State::CEILING:
        if (!running) {  // user switched it off: back to idle; the ceiling may retry later
          this->state = State::IDLE;
          break;
        }
        if (rh < this->p.rh_off_abs) {
          this->state = State::IDLE;
          this->reason = "ceiling ok";
          return Action::TURN_OFF;
        }
        if (since >= this->p.settle_hold_ms && flat_for >= this->p.settle_hold_ms) {
          // venting is not lowering the humidity: the incoming air is as humid as the room
          this->state = State::IDLE;
          this->no_effect_ = true;
          this->no_effect_ms_ = now;
          this->reason = "no effect";
          return Action::TURN_OFF;
        }
        this->reason = "ceiling";
        return Action::NONE;

      case State::IDLE:
        break;
    }

    // IDLE
    if (running) {
      if (finished) {  // shower cycle just completed
        this->reason = finished;
        return Action::TURN_OFF;
      }
      if (above) {  // a manual run in a humid room becomes a ceiling run
        this->state = State::CEILING;
        this->reason = "ceiling";
        return Action::NONE;
      }
      // manual run (or leftover): stop once the room is dry or steady
      if (since >= this->p.min_cycle_ms &&
          (this->excess < this->p.ah_off_excess || flat_for >= this->p.settle_hold_ms)) {
        this->reason = this->excess < this->p.ah_off_excess ? "dry" : "settled";
        return Action::TURN_OFF;
      }
      this->reason = "manual run";
      return Action::NONE;
    }

    // fan off: RH ceiling
    if (above_for >= this->p.ceil_hold_ms) {
      const bool retry_ok = !this->no_effect_ || now - this->no_effect_ms_ >= this->p.abs_retry_ms;
      if (retry_ok && since >= this->p.min_cycle_ms) {
        this->no_effect_ = false;
        this->state = State::CEILING;
        this->reason = "ceiling";
        return Action::TURN_ON;
      }
      this->reason = "ceiling wait";
      return Action::NONE;
    }
    this->reason = "idle";
    return Action::NONE;
  }

 private:
  // Tracks how long `cond` has been continuously true; returns 0 while false.
  static uint32_t hold(bool &on, uint32_t &since, bool cond, uint32_t now) {
    if (!cond) {
      on = false;
      return 0;
    }
    if (!on) {
      on = true;
      since = now;
    }
    return now - since;
  }

  bool flat_ = false, fall_ = false, above_ = false;
  uint32_t flat_since_ = 0, fall_since_ = 0, above_since_ = 0;
  bool have_data_ = false;
  uint32_t last_data_ms_ = 0;
  bool no_effect_ = false;
  uint32_t no_effect_ms_ = 0;
};

// The firmware's single controller instance. (ESPHome declares `globals:` before it
// pulls in `includes:`, so a FanLogic global would not compile; lambdas run after the
// include and can use this instead.)
inline FanLogic &controller() {
  static FanLogic instance;
  return instance;
}

}  // namespace fan_logic
