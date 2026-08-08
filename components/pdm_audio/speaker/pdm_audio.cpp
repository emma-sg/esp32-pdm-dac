#include "pdm_audio.h"

#ifdef USE_ESP32

#include <algorithm>
#include <driver/i2s_pdm.h>
#include <string.h>
#include <vector>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::pdm_audio {

static const char *const TAG = "pdm_audio";

// Each DMA descriptor holds ~10ms of audio, and we keep a handful in flight so
// scheduling jitter never starves the I2S peripheral (which would cause audible
// gaps) nor stalls the writer for long.
static constexpr uint32_t DMA_BUFFER_DURATION_MS = 10;
static constexpr size_t DMA_BUFFERS_COUNT = 6;
static constexpr size_t TASK_STACK_SIZE = 4096;
static constexpr ssize_t TASK_PRIORITY = 19;

enum TaskEventBits : uint32_t {
  BIT_COMMAND_STOP = (1 << 0),
  BIT_TASK_STARTING = (1 << 10),
  BIT_TASK_RUNNING = (1 << 11),
  BIT_TASK_STOPPED = (1 << 13),
};

void PDMAudioSpeaker::setup() {
  this->event_group_ = xEventGroupCreate();
  if (this->event_group_ == nullptr) {
    ESP_LOGE(TAG, "Failed to create event group");
    this->mark_failed();
    return;
  }
  // PDM TX is fixed to 16-bit mono; advertise that as our stream format so
  // upstream sources (media_player, speaker.play) send compatible PCM.
  this->audio_stream_info_ = audio::AudioStreamInfo(16, 1, this->sample_rate_);
}

void PDMAudioSpeaker::dump_config() {
  ESP_LOGCONFIG(TAG, "PDM Audio Speaker:");
  ESP_LOGCONFIG(TAG, "  Line mode: %s",
                this->line_mode_ == LineMode::DAC ? "dac" : "codec");
  ESP_LOGCONFIG(TAG, "  Data pin: %d", static_cast<int>(this->dout_pin_));
  if (this->line_mode_ == LineMode::CODEC) {
    ESP_LOGCONFIG(TAG, "  Clock pin: %d", static_cast<int>(this->clk_pin_));
  }
  ESP_LOGCONFIG(TAG, "  Sample rate: %u Hz", (unsigned)this->sample_rate_);
  ESP_LOGCONFIG(TAG, "  Buffer duration: %u ms",
                (unsigned)this->buffer_duration_ms_);
}

void PDMAudioSpeaker::loop() {
  if (this->event_group_ == nullptr)
    return;

  // If the task has signalled it stopped, reap it.
  if (xEventGroupGetBits(this->event_group_) & BIT_TASK_STOPPED) {
    xEventGroupClearBits(this->event_group_, BIT_TASK_STOPPED |
                                                 BIT_TASK_STARTING |
                                                 BIT_TASK_RUNNING);
    if (this->task_handle_ != nullptr) {
      vTaskDelete(this->task_handle_);
      this->task_handle_ = nullptr;
    }
    this->stop_i2s_driver_();
    if (this->stream_buffer_ != nullptr) {
      vStreamBufferDelete(this->stream_buffer_);
      this->stream_buffer_ = nullptr;
    }
    this->state_ = speaker::STATE_STOPPED;
  }
}

void PDMAudioSpeaker::set_volume(float volume) {
  this->volume_ = std::clamp(volume, 0.0f, 1.0f);
  this->volume_factor_ = static_cast<int16_t>(this->volume_ * 32767.0f);
}

size_t PDMAudioSpeaker::play(const uint8_t *data, size_t length,
                             TickType_t ticks_to_wait) {
  if (this->is_failed() || length == 0)
    return 0;

  this->start();

  if (this->stream_buffer_ == nullptr)
    return 0;

  size_t bytes_written =
      xStreamBufferSend(this->stream_buffer_, data, length, ticks_to_wait);
  return bytes_written;
}

void PDMAudioSpeaker::start() {
  if (this->is_failed())
    return;
  if (this->state_ != speaker::STATE_STOPPED)
    return;

  this->state_ = speaker::STATE_STARTING;
  this->stop_gracefully_ = false;
  this->task_stop_requested_ = false;

  if (!this->start_i2s_driver_()) {
    this->state_ = speaker::STATE_STOPPED;
    return;
  }

  this->start_task_();
}

void PDMAudioSpeaker::stop() {
  if (this->state_ == speaker::STATE_STOPPED)
    return;
  this->task_stop_requested_ = true;
  this->stop_gracefully_ = false;
  // The task polls task_stop_requested_ each iteration; its
  // xStreamBufferReceive timeout bounds the wake latency to ~one DMA buffer
  // (~10ms).
  this->state_ = speaker::STATE_STOPPING;
}

void PDMAudioSpeaker::finish() {
  if (this->state_ == speaker::STATE_STOPPED)
    return;
  // Graceful stop: let the task drain remaining buffered audio before exiting.
  this->stop_gracefully_ = true;
  this->state_ = speaker::STATE_STOPPING;
}

bool PDMAudioSpeaker::start_i2s_driver_() {
  if (this->tx_handle_ != nullptr)
    return true;

  // PDM is simplex; the channel must live on I2S0 on most variants, so let the
  // driver pick (I2S_NUM_AUTO resolves to the first available controller).
  i2s_chan_config_t chan_cfg =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chan_cfg.auto_clear = true;

  esp_err_t err = i2s_new_channel(&chan_cfg, &this->tx_handle_, nullptr);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Allocating I2S TX channel failed: %s", esp_err_to_name(err));
    return false;
  }

  i2s_pdm_tx_config_t pdm_cfg = {};
  pdm_cfg.gpio_cfg = {
      .clk = this->clk_pin_,
      .dout = this->dout_pin_,
      .invert_flags = {.clk_inv = false},
  };

  if (this->line_mode_ == LineMode::CODEC) {
    // Codec line: clock + data, PCM-written, hardware PCM2PDM with HP filter.
    pdm_cfg.clk_cfg = I2S_PDM_TX_CLK_DEFAULT_CONFIG(this->sample_rate_);
    pdm_cfg.slot_cfg = I2S_PDM_TX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                      I2S_SLOT_MODE_MONO);
#if SOC_I2S_HW_VERSION_2
  } else {
    // DAC line: data-only, optimize the sigma-delta scaling for analog
    // recovery.
    pdm_cfg.clk_cfg = I2S_PDM_TX_CLK_DAC_DEFAULT_CONFIG(this->sample_rate_);
    pdm_cfg.slot_cfg = I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#else
  } else {
    // DAC line mode (sigma-delta tuned for analog recovery) requires I2S
    // hardware version 2 (ESP32-S3/C3/C6/H2/P4). The original ESP32 only
    // supports the codec-style config, so fall back to it here; config-time
    // validation steers users toward `codec` on the original ESP32.
    pdm_cfg.clk_cfg = I2S_PDM_TX_CLK_DEFAULT_CONFIG(this->sample_rate_);
    pdm_cfg.slot_cfg = I2S_PDM_TX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                      I2S_SLOT_MODE_MONO);
#endif
  }

  err = i2s_channel_init_pdm_tx_mode(this->tx_handle_, &pdm_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Initializing PDM TX mode failed: %s", esp_err_to_name(err));
    i2s_del_channel(this->tx_handle_);
    this->tx_handle_ = nullptr;
    return false;
  }

  return true;
}

bool PDMAudioSpeaker::enable_channel_() {
  if (this->channel_enabled_ || this->tx_handle_ == nullptr)
    return this->channel_enabled_;
  esp_err_t err = i2s_channel_enable(this->tx_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Enabling I2S TX channel failed: %s", esp_err_to_name(err));
    return false;
  }
  this->channel_enabled_ = true;
  return true;
}

void PDMAudioSpeaker::stop_i2s_driver_() {
  if (this->tx_handle_ == nullptr)
    return;
  esp_err_t err = i2s_channel_disable(this->tx_handle_);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_LOGW(TAG, "Disabling I2S TX channel failed: %s", esp_err_to_name(err));
  }
  err = i2s_del_channel(this->tx_handle_);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Deleting I2S TX channel failed: %s", esp_err_to_name(err));
  }
  this->tx_handle_ = nullptr;
  this->channel_enabled_ = false;
}

void PDMAudioSpeaker::ramp_down_and_disable_() {
  if (this->tx_handle_ == nullptr || !this->channel_enabled_)
    return;

  // PDM silence is 0x0000 (50% duty cycle, ~1.65V avg). Full-negative 0x8000
  // (-32768) produces 0% duty cycle = 0V average. Ramp from silence to full-
  // negative over a few ms so the pin's average voltage eases from 1.65V to 0V
  // instead of snapping — this suppresses the click/pop on stop.
  const size_t dma_buffer_bytes =
      this->sample_rate_ * 2 * DMA_BUFFER_DURATION_MS / 1000;
  const uint32_t ramp_frames = this->sample_rate_ / 100; // ~10ms
  const size_t ramp_bytes =
      std::min((size_t)(ramp_frames * 2), dma_buffer_bytes);
  std::vector<int16_t> ramp(ramp_frames);
  for (uint32_t i = 0; i < ramp_frames; i++) {
    // Linear fade from 0 (silence) to -32768 (0V): the PDM hardware sigma-delta
    // maps the sample value to the duty cycle, so this ramps the DC level.
    ramp[i] = static_cast<int16_t>(-(int32_t)(32768 * i / ramp_frames));
  }
  size_t written = 0;
  i2s_channel_write(this->tx_handle_, ramp.data(), ramp_bytes, &written,
                    pdMS_TO_TICKS(50));

  // Now hold full-negative (0V) briefly to let it settle, then disable.
  std::vector<int16_t> zero_vol(ramp_frames, -32768);
  i2s_channel_write(this->tx_handle_, zero_vol.data(), ramp_bytes, &written,
                    pdMS_TO_TICKS(50));

  esp_err_t err = i2s_channel_disable(this->tx_handle_);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_LOGW(TAG, "Disabling I2S TX channel failed: %s", esp_err_to_name(err));
  }
  this->channel_enabled_ = false;
}

void PDMAudioSpeaker::start_task_() {
  // Stream buffer sized by duration; 16-bit mono => 2 bytes/frame.
  const size_t bytes_per_frame = 2;
  // bytes = (sample_rate frames/s) * (bytes_per_frame) * (ms / 1000 s)
  size_t buffer_bytes =
      this->sample_rate_ * bytes_per_frame * this->buffer_duration_ms_ / 1000;
  // Guarantee at least a few DMA buffers worth.
  const size_t min_bytes = DMA_BUFFERS_COUNT * this->sample_rate_ *
                           bytes_per_frame * DMA_BUFFER_DURATION_MS / 1000;
  if (buffer_bytes < min_bytes)
    buffer_bytes = min_bytes;

  this->stream_buffer_ =
      xStreamBufferCreate(buffer_bytes, bytes_per_frame * 64);
  if (this->stream_buffer_ == nullptr) {
    ESP_LOGE(TAG, "Failed to create stream buffer");
    this->stop_i2s_driver_();
    this->state_ = speaker::STATE_STOPPED;
    return;
  }

  if (this->event_group_ != nullptr)
    xEventGroupClearBits(this->event_group_, BIT_COMMAND_STOP |
                                                 BIT_TASK_STOPPED |
                                                 BIT_TASK_RUNNING);

  BaseType_t res = xTaskCreate(speaker_task_, "pdm_audio", TASK_STACK_SIZE,
                               this, TASK_PRIORITY, &this->task_handle_);
  if (res != pdPASS) {
    ESP_LOGE(TAG, "Failed to create speaker task");
    vStreamBufferDelete(this->stream_buffer_);
    this->stream_buffer_ = nullptr;
    this->stop_i2s_driver_();
    this->state_ = speaker::STATE_STOPPED;
  }
}

void PDMAudioSpeaker::speaker_task_(void *params) {
  auto *self = static_cast<PDMAudioSpeaker *>(params);
  if (self->event_group_ != nullptr)
    xEventGroupSetBits(self->event_group_,
                       BIT_TASK_STARTING | BIT_TASK_RUNNING);
  self->run_task_();
  if (self->event_group_ != nullptr) {
    xEventGroupClearBits(self->event_group_, BIT_TASK_RUNNING);
    xEventGroupSetBits(self->event_group_, BIT_TASK_STOPPED);
  }
  // Spin until loop() reaps and deletes this task (matches ESPHome convention).
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void PDMAudioSpeaker::run_task_() {
  // Each I2S DMA buffer holds ~10ms of mono 16-bit audio.
  const size_t dma_buffer_bytes =
      this->sample_rate_ * 2 * DMA_BUFFER_DURATION_MS / 1000;
  std::vector<uint8_t> tx_buf;
  tx_buf.resize(dma_buffer_bytes);

  const TickType_t write_timeout =
      pdMS_TO_TICKS(DMA_BUFFER_DURATION_MS * (DMA_BUFFERS_COUNT + 1));
  uint32_t last_data_time = millis();

  while (!this->task_stop_requested_) {
    // Graceful stop: drain remaining buffered audio, then exit.
    if (this->stop_gracefully_ && !this->has_buffered_data()) {
      break;
    }

    size_t avail = xStreamBufferBytesAvailable(this->stream_buffer_);
    if (avail == 0) {
      // No data: emit silence if a hard stop is pending, otherwise wait
      // briefly.
      if (this->stop_gracefully_) {
        break;
      }
      // Timeout: if no audio has arrived for the configured period, stop.
      if (this->timeout_ms_ > 0 &&
          (millis() - last_data_time) > this->timeout_ms_) {
        break;
      }
      // Wait for data to arrive.
      size_t got = xStreamBufferReceive(this->stream_buffer_, tx_buf.data(),
                                        dma_buffer_bytes,
                                        pdMS_TO_TICKS(DMA_BUFFER_DURATION_MS));
      if (got > 0) {
        if (!this->channel_enabled_ && !this->enable_channel_())
          break;
        last_data_time = millis();
        this->apply_volume_(tx_buf.data(), got);
        // Pad the remainder with silence so we always write a full DMA buffer.
        if (got < dma_buffer_bytes)
          memset(tx_buf.data() + got, 0, dma_buffer_bytes - got);
        size_t written = 0;
        i2s_channel_write(this->tx_handle_, tx_buf.data(), dma_buffer_bytes,
                          &written, write_timeout);
      }
      continue;
    }
    // Drain as much as fits in one DMA buffer.
    size_t to_read = std::min(avail, dma_buffer_bytes);
    size_t got =
        xStreamBufferReceive(this->stream_buffer_, tx_buf.data(), to_read, 0);
    if (got == 0)
      continue;

    if (!this->channel_enabled_ && !this->enable_channel_())
      break;

    last_data_time = millis();
    this->apply_volume_(tx_buf.data(), got);
    if (got < dma_buffer_bytes)
      memset(tx_buf.data() + got, 0, dma_buffer_bytes - got);

    size_t written = 0;
    esp_err_t err =
        i2s_channel_write(this->tx_handle_, tx_buf.data(), dma_buffer_bytes,
                          &written, write_timeout);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "i2s_channel_write failed: %s", esp_err_to_name(err));
      break;
    }
  }

  // Ramp the PDM DC level from silence (1.65V) down to 0V, then disable the
  // channel. This suppresses the click/pop on stop. If the channel was never
  // enabled (no audio ever arrived), just clean up.
  if (this->channel_enabled_) {
    this->ramp_down_and_disable_();
  }
}

void PDMAudioSpeaker::apply_volume_(uint8_t *data, size_t bytes) {
  if (this->volume_factor_ == 32767 || bytes < 2)
    return;
  auto *samples = reinterpret_cast<int16_t *>(data);
  const size_t count = bytes / 2;
  // Q15 fixed-point scaling: sample * factor / 32768.
  for (size_t i = 0; i < count; i++) {
    int32_t s = (static_cast<int32_t>(samples[i]) * this->volume_factor_) >> 15;
    samples[i] = static_cast<int16_t>(s);
  }
}

} // namespace esphome::pdm_audio

#endif // USE_ESP32
