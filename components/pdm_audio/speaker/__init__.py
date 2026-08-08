import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import esp32, speaker
from esphome.components.esp32 import (
    add_idf_sdkconfig_option,
    include_builtin_idf_component,
)
from esphome.const import CONF_ID, CONF_NUMBER, CONF_SAMPLE_RATE

from .. import pdm_audio_ns

CODEOWNERS = ["@emma"]
DEPENDENCIES = ["speaker"]

CONF_DOUT_PIN = "dout_pin"
CONF_CLK_PIN = "clk_pin"
CONF_LINE_MODE = "line_mode"
CONF_BUFFER_DURATION = "buffer_duration"
CONF_TIMEOUT = "timeout"

PDMAudioSpeaker = pdm_audio_ns.class_("PDMAudioSpeaker", cg.Component, speaker.Speaker)

LineMode = pdm_audio_ns.enum("LineMode", is_class=True)
LINE_MODES = {
    "dac": LineMode.DAC,
    "codec": LineMode.CODEC,
}

# DAC line mode (sigma-delta tuned for analog recovery) requires I2S hardware
# version 2. The codec line mode works on the original ESP32 too.
DAC_VARIANTS = [
    esp32.VARIANT_ESP32S3,
    esp32.VARIANT_ESP32C3,
    esp32.VARIANT_ESP32C6,
    esp32.VARIANT_ESP32H2,
    esp32.VARIANT_ESP32P4,
]


def _validate_variant(config):
    variant = esp32.get_esp32_variant()
    if config[CONF_LINE_MODE] == "dac" and variant not in DAC_VARIANTS:
        raise cv.Invalid(
            f"'dac' line mode requires I2S hardware version 2; {variant} only supports "
            f"'codec' line mode. Set line_mode: codec with a clock + data pin."
        )
    if config[CONF_LINE_MODE] == "codec" and CONF_CLK_PIN not in config:
        raise cv.Invalid(
            "'codec' line mode requires a clk_pin (PDM clock) in addition to dout_pin."
        )
    return config


CONFIG_SCHEMA = cv.All(
    speaker.SPEAKER_SCHEMA.extend(
        cv.Schema(
            {
                cv.GenerateID(): cv.declare_id(PDMAudioSpeaker),
                cv.Required(CONF_DOUT_PIN): pins.internal_gpio_output_pin_schema,
                cv.Optional(CONF_CLK_PIN): pins.internal_gpio_output_pin_schema,
                cv.Optional(CONF_LINE_MODE, default="dac"): cv.one_of(
                    *LINE_MODES, lower=True
                ),
                cv.Optional(CONF_SAMPLE_RATE, default=16000): cv.int_range(
                    min=8000, max=48000
                ),
                cv.Optional(
                    CONF_BUFFER_DURATION, default="500ms"
                ): cv.positive_time_period_milliseconds,
                cv.Optional(
                    CONF_TIMEOUT, default="500ms"
                ): cv.positive_time_period_milliseconds,
            }
        )
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_variant,
)


async def to_code(config):
    # Pull the ESP-IDF I2S driver (with PDM TX support) into the build.
    # ESPHome excludes built-in IDF components by default to save compile time;
    # the PDM TX APIs in driver/i2s_pdm.h live in this component.
    include_builtin_idf_component("esp_driver_i2s")
    # Helps avoid callbacks being skipped due to processor load.
    add_idf_sdkconfig_option("CONFIG_I2S_ISR_IRAM_SAFE", True)

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await speaker.register_speaker(var, config)

    # The pin schema returns a full pin dict; the IDF I2S driver wants the raw
    # GPIO number, so extract CONF_NUMBER from it.
    cg.add(var.set_dout_pin(config[CONF_DOUT_PIN][CONF_NUMBER]))
    if clk_pin := config.get(CONF_CLK_PIN):
        cg.add(var.set_clk_pin(clk_pin[CONF_NUMBER]))
    cg.add(var.set_line_mode(LINE_MODES[config[CONF_LINE_MODE]]))
    cg.add(var.set_sample_rate(config[CONF_SAMPLE_RATE]))
    cg.add(var.set_buffer_duration(config[CONF_BUFFER_DURATION]))
    cg.add(var.set_timeout(config[CONF_TIMEOUT]))
