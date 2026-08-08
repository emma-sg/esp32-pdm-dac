import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components.esp32 import add_idf_sdkconfig_option, include_builtin_idf_component

# Codegen namespace; the C++ class lives in esphome::pdm_audio to match the
# component directory name (ESPHome requires the namespace to match).
pdm_audio_ns = cg.esphome_ns.namespace("pdm_audio")

# Pull the ESP-IDF I2S driver (with PDM TX support) into the build. ESPHome
# excludes built-in IDF components by default to save compile time; the PDM TX
# APIs in driver/i2s_pdm.h live in this component.
DEPENDENCIES = ["esp32"]

# This is a platform-style component: users configure it via
# `speaker: - platform: pdm_audio` (see speaker/__init__.py). The top-level
# component exists to own the namespace and inject the IDF I2S driver into the
# build, so it accepts no direct configuration.
CONFIG_SCHEMA = cv.Schema({})


async def to_code(config):
    include_builtin_idf_component("esp_driver_i2s")
    # Helps avoid callbacks being skipped due to processor load.
    add_idf_sdkconfig_option("CONFIG_I2S_ISR_IRAM_SAFE", True)
