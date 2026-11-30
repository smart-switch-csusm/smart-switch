"""Shared Smart Switch C++: fan decisions, ESP-NOW message format and pairing.

Adding `smart_switch:` to a device YAML makes ESPHome compile these headers into the
firmware, so lambdas can use fan_logic::, proto:: and pairing::. The headers are plain C++
with no ESPHome dependencies; test/ compiles the same files on a PC.
"""

import esphome.codegen as cg
import esphome.config_validation as cv

CODEOWNERS = []

CONFIG_SCHEMA = cv.Schema({})


async def to_code(config):
    cg.add_global(cg.RawStatement('#include "esphome/components/smart_switch/fan_logic.h"'))
    cg.add_global(cg.RawStatement('#include "esphome/components/smart_switch/pairing.h"'))
