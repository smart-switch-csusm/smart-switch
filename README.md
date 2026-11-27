# smart-switch

Firmware for a two-node smart bathroom switch: a **sensor node** (temperature/humidity
sensor + fan relay) and a **switch node** (light relay, PIR, light and fan buttons),
linked directly over ESP-NOW with no Wi-Fi in normal use. Built on ESPHome.

## The code lives in two repositories

| Repository | What it holds |
|---|---|
| **[`smart-switch-csusm/smart-switch-esphome`](https://github.com/smart-switch-csusm/smart-switch-esphome/tree/rate-of-change)**: our fork of the official [esphome/esphome](https://github.com/esphome/esphome), branch `rate-of-change` | The **derivative**: a new built-in sensor component, `esphome/components/rate_of_change/`, written in ESPHome's own component format, plus its tests in `tests/rate_of_change/` |
| **this repo** | The product: device configurations, the fan decision logic, the scenario simulator, and the live plot tool |

Official ESPHome has no derivative sensor (the word only appears inside the PID
controller), so the fork **adds** one. Device configurations load it from the fork with:

```yaml
external_components:
  - source: github://smart-switch-csusm/smart-switch-esphome@rate-of-change
    components: [rate_of_change]
```

`external_components` is ESPHome's standard way to use a component from a fork. It looks
in the fork's `esphome/components/` folder, so the stock ESPHome Device Builder works
unchanged. The first build downloads a shallow copy of the fork (~80 MB), cached afterwards.

## Files in this repo

```
sensor-node-ui.yaml        sensor node, paste-ready for the Device Builder UI (two sensors, final logic)
sensor-node.yaml           sensor node, production (one SHT4x, maintenance-mode OTA)
sensor_node_test.yaml      sensor node, two-SHT4x test build using logic/fan_logic.h
switch-node.yaml           switch node (light relay, PIR, buttons)
common/maintenance.yaml    Wi-Fi hotspot for OTA updates, off in normal use
logic/fan_logic.h          ALL fan decisions, as plain C++ shared by firmware and simulator
logic/protocol.h           versioned ESP-NOW message format (not yet wired into the node YAMLs)
test/sim_fan.cpp           scenario simulator: bathroom physics + the real fan_logic.h
test/sim_results.txt       latest simulator results
test/test_slope.cpp        unit test of the derivative math
test/test_protocol.cpp     unit tests of the message format
test/third_party/slope.h   copy of the fork's slope.h for the host tests (keep identical)
tools/sensor-plot.html     live serial plot (Chrome/Edge)
secrets.example.yaml       copy to secrets.yaml (never committed) and fill in
```

## How the derivative works

`rate_of_change` fits a least-squares line through the last N readings of its source
sensor and publishes the slope, using real timestamps (uneven spacing handled,
`millis()` rollover safe). For N evenly spaced samples with noise variance σ²:

    Var(slope) = 12σ² / (Δt² · N(N² − 1))    vs.    2σ² / Δt²  for a two-point difference

With N = 12 that is about 17× less noise than a two-point difference (checked in
`test/test_slope.cpp`). The sensor node applies it to **absolute humidity** (g/m³),
computed from temperature and RH, so a shower produces the same rate in every season.

## Fan logic (final, "variant E")

- **On, shower:** absolute humidity rising faster than `ah_rise_rate` *and* more than
  `ah_min_excess` above the learned baseline
- **On, ceiling:** RH above 60%
- **Off, dry:** back within `ah_off_excess` of baseline and no longer rising (after a 3 min minimum)
- **Caps:** 30 min for shower runs, 15 min for ceiling/manual runs; 10 min before the ceiling may restart
- **Manual:** a button press pauses automation for `override_time`

## Tests

```
cd test
g++ -std=c++17 -O2 -I../logic -Ithird_party sim_fan.cpp -o sim_fan && ./sim_fan
g++ -std=c++17 -O1 -Ithird_party test_slope.cpp -o test_slope && ./test_slope
./sim_fan telemetry 14 > heavy.log      # replay in tools/sensor-plot.html ("Replay log file")
SIM_SEED=7 ./sim_fan                    # different sensor noise
SIM_RH_OFF=none SIM_LEARN_DOWN=1 ./sim_fan   # variant E settings
```
The component's own build tests live in the fork, `tests/components/rate_of_change/`.

## Firmware updates (OTA) without Wi-Fi
1. Hold the **fan button** on the switch 8-20 s. Both nodes open a hotspot for 10 min.
2. Build in the Device Builder and download the .bin (OTA format).
3. Join the node's hotspot (password = `ap_password`), open http://192.168.4.1, upload the .bin.

The first flash of a new board is over USB. Copy `secrets.example.yaml` to `secrets.yaml` first.
