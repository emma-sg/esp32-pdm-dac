import esphome.codegen as cg

# Codegen namespace; the C++ class lives in esphome::pdm_audio to match the
# component directory name (ESPHome requires the namespace to match).
pdm_audio_ns = cg.esphome_ns.namespace("pdm_audio")

# ESP32 only: PDM TX is an ESP32 I2S peripheral feature.
DEPENDENCIES = ["esp32"]
