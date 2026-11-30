# smart-switch

Firmware for a two-node smart bathroom switch: a **sensor node** (temperature/humidity
sensor + fan relay) and a **switch node** (light relay, PIR, light and fan buttons),
linked directly over ESP-NOW with no Wi-Fi in normal use. Built on ESPHome.

## The code lives in two repositories

| Repository | What it holds |
|---|---|
| **[`smart-switch-csusm/smart-switch-esphome`](https://github.com/smart-switch-csusm/smart-switch-esphome/tree/rate-of-change)**: our fork of the official [esphome/esphome](https://github.com/esphome/esphome), branch `rate-of-change` | The **derivative**: a new built-in sensor component, `esphome/components/rate_of_change/`, written in ESPHome's own component format, plus its tests in `tests/rate_of_change/` |
| **this repo** | The product: device configurations, fan logic, message format, automatic pairing, tests and tools |

Official ESPHome has no derivative sensor (the word only appears inside the PID
controller), so the fork **adds** one.

## Every YAML is paste-ready

The device files pull everything shared from GitHub, so a single YAML file is all the
ESPHome Device Builder needs:

```yaml
external_components:
  - source: github://smart-switch-csusm/smart-switch-esphome@rate-of-change   # derivative
    components: [rate_of_change]
  - source: github://smart-switch-csusm/smart-switch@main                     # this repo
    components: [smart_switch]
packages:
  shared:
    url: https://github.com/smart-switch-csusm/smart-switch
    ref: main
    files: [common/pairing.yaml, common/maintenance.yaml]
```

The first build downloads the fork once (~80 MB); later builds use the cache.
Your `secrets.yaml` in the Device Builder needs `ap_password` (8+ characters) and `ota_password`.

## Files

```
sensor-node.yaml                 sensor node (one SHT4x). Same file for every sensor node.
switch-node.yaml                 switch node. Same file for every switch node.
sensor_node_test.yaml            sensor node with a second SHT4x for comparison (generated from sensor-node.yaml)
common/pairing.yaml              automatic pairing wiring (ESP-NOW hooks, partner saved in flash)
common/maintenance.yaml          Wi-Fi hotspot for OTA updates, off in normal use
components/smart_switch/         shared C++, plain (no ESPHome types), compiled into the firmware
  fan_logic.h                    ALL fan decisions
  protocol.h                     ESP-NOW message format (versioned)
  pairing.h                      automatic pairing handshake and rules
test/sim_fan.cpp                 fan scenario simulator: bathroom physics + the real fan_logic.h
test/test_pairing.cpp            pairing tests with a simulated radio (loss, several kits, reboots)
test/test_protocol.cpp           message-format tests
test/test_slope.cpp              derivative math tests
test/third_party/slope.h         copy of the fork's slope.h for the host tests (keep identical)
test/sim_results.txt             latest fan simulator results
test/pairing_results.txt         latest pairing test results
tools/sensor-plot.html           live serial plot (Chrome/Edge)
secrets.example.yaml             copy into your Device Builder's secrets.yaml and fill in
```

## Setting up new nodes (automatic pairing)

1. Flash `sensor-node.yaml` to the sensor board and `switch-node.yaml` to the switch board,
   over USB (Device Builder: Install, then the USB option). No per-board editing.
2. Power both up within range of each other. An unpaired switch enters pairing mode for
   3 minutes (on-board blue LED blinks); an unpaired sensor listens for it.
3. They find each other in a few seconds. The light flashes 3 times and the fan relay
   clicks once. Each node saves its partner in flash; reboots and power cuts keep it.

**Re-pairing** (replacement node, or crossed kits): turn the sensor's power off and on (a
paired sensor accepts a new switch only in its first 3 minutes after power-up), then hold
the switch's **light** button 8-20 s.

**Several kits on one bench:** pair one kit at a time, or set `pair_min_rssi` (e.g. `"-45"`)
in both files so nodes ignore radios more than a meter or two away.

How it works: the switch broadcasts a pairing request with a random number for that
attempt; the first sensor that is allowed to pair answers; the switch confirms that one
sensor by its MAC address; the sensor saves the switch and acknowledges; the switch saves
the sensor. Lost messages are repeated. A failed attempt never erases an existing pairing.
Full rules: `components/smart_switch/pairing.h`.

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
- **On, ceiling:** RH above 60% (no 50% off limit)
- **Off, dry:** back within `ah_off_excess` of baseline and no longer rising (after a 3 min minimum)
- **Caps:** 30 min for shower runs, 15 min for ceiling/manual runs; 10 min before the ceiling may restart
- **Manual:** a button press pauses automation for `override_time`

## Tests

```
cd test
g++ -std=c++17 -O2 -I../components/smart_switch -Ithird_party sim_fan.cpp -o sim_fan && ./sim_fan
g++ -std=c++17 -O2 -I../components/smart_switch test_pairing.cpp -o test_pairing && ./test_pairing
g++ -std=c++17 test_protocol.cpp -o test_protocol && ./test_protocol
g++ -std=c++17 -Ithird_party test_slope.cpp -o test_slope && ./test_slope
./sim_fan telemetry 14 > heavy.log      # replay in tools/sensor-plot.html ("Replay log file")
SIM_SEED=7 ./sim_fan                    # different sensor noise
SIM_RH_OFF=none SIM_LEARN_DOWN=1 ./sim_fan   # variant E settings (what the firmware uses)
```

## Firmware updates (OTA) without Wi-Fi
1. Hold the **fan button** on the switch 8-20 s. Both nodes open a hotspot for 10 min.
2. Build in the Device Builder and download the .bin (OTA format).
3. Join the node's hotspot (password = `ap_password`), open http://192.168.4.1, upload the .bin.

The first flash of a new board is over USB.
