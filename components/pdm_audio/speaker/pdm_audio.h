#pragma once

#ifdef USE_ESP32

#include <driver/i2s_pdm.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/stream_buffer.h>

#include "esphome/components/audio/audio.h"
#include "esphome/components/speaker/speaker.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"

namespace esphome::pdm_audio {

/// PDM TX line mode: how the PDM bitstream is presented on the pins.
enum class LineMode : uint8_t {
  /// DAC line mode: a single data pin carries the PDM bitstream, intended for a
  /// passive low-pass filter into an analog amplifier (e.g. NS4150). One GPIO.
  /// Requires I2S hardware version 2 (ESP32-S3 / C3 / C6 / H2 / P4).
  DAC = 0,
  /// Codec line mode: a clock pin plus a data pin, intended for a PDM-input
  /// class-D amplifier (e.g. MAX98358) that decodes the PDM stream itself. Two
  /// GPIOs.
  CODEC = 1,
};

/// ESPHome `speaker` platform that emits Pulse Density Modulated audio via the
/// ESP32 I2S peripheral's PDM TX mode. The peripheral's hardware sigma-delta
/// (PCM->PDM) converter and DMA engine do the high-frequency pin toggling, so
/// the CPU cost is just one blocking `i2s_channel_write` per buffer.
///
/// Two line modes are supported:
///  - `dac`:   one data GPIO + low-pass filter -> analog amplifier/speaker
///  - `codec`: clock + data GPIOs -> PDM-input amplifier (MAX98358 & friends)
class PDMAudioSpeaker : public Component, public speaker::Speaker {
public:
  float get_setup_priority() const override {
    return esphome::setup_priority::PROCESSOR;
  }

  void setup() override;
  void dump_config() override;
  void loop() override;

  // --- configuration setters (called from codegen) ---
  void set_dout_pin(uint8_t pin) { this->dout_pin_ = (gpio_num_t)pin; }
  void set_clk_pin(uint8_t pin) { this->clk_pin_ = (gpio_num_t)pin; }
  void set_sample_rate(uint32_t rate) { this->sample_rate_ = rate; }
  void set_line_mode(LineMode mode) { this->line_mode_ = mode; }
  void set_buffer_duration(uint32_t ms) { this->buffer_duration_ms_ = ms; }
  void set_timeout(uint32_t ms) { this->timeout_ms_ = ms; }
  void set_volume(float volume) override;
  float get_volume() override { return this->volume_; }

  // --- Speaker interface ---
  size_t play(const uint8_t *data, size_t length,
              TickType_t ticks_to_wait) override;
  size_t play(const uint8_t *data, size_t length) override {
    return this->play(data, length, 0);
  }
  void start() override;
  void stop() override;
  void finish() override;
  bool has_buffered_data() const override {
    return this->stream_buffer_ != nullptr &&
           xStreamBufferBytesAvailable(this->stream_buffer_) > 0;
  }

protected:
  /// Allocates and initializes the I2S TX channel (does not enable it).
  bool start_i2s_driver_();
  /// Disables and deletes the I2S TX channel, releasing the peripheral.
  void stop_i2s_driver_();
  /// Enables the I2S TX channel (deferred from start_i2s_driver_ to suppress
  /// boot click).
  bool enable_channel_();
  /// Ramps the PDM DC level from silence (50% duty) to 0V (0% duty), then
  /// disables the channel. Suppresses the click/pop when the output stops.
  void ramp_down_and_disable_();
  /// Creates the speaker task and stream buffer if not already running.
  void start_task_();
  /// Static FreeRTOS task entry point.
  static void speaker_task_(void *params);
  /// Main task loop: drains the stream buffer into the I2S DMA engine.
  void run_task_();
  /// Scales int16 samples in place by the current Q15 volume factor.
  void apply_volume_(uint8_t *data, size_t bytes);

  gpio_num_t dout_pin_{(gpio_num_t)-1};
  gpio_num_t clk_pin_{(gpio_num_t)-1};
  uint32_t sample_rate_{16000};
  LineMode line_mode_{LineMode::DAC};
  uint32_t buffer_duration_ms_{500};
  uint32_t timeout_ms_{500};

  float volume_{1.0f};
  /// Q15 fixed-point volume factor (0..32767) derived from `volume_`.
  int16_t volume_factor_{32767};

  i2s_chan_handle_t tx_handle_{nullptr};
  bool channel_enabled_{false};
  StreamBufferHandle_t stream_buffer_{nullptr};
  TaskHandle_t task_handle_{nullptr};
  EventGroupHandle_t event_group_{nullptr};

  bool stop_gracefully_{false};
  /// Set when the task should exit; cleared on (re)start.
  volatile bool task_stop_requested_{false};
};

} // namespace esphome::pdm_audio

#endif // USE_ESP32
