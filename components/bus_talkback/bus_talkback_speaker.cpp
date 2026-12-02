#include "bus_talkback_speaker.h"

#ifdef USE_ESP32

#include <cmath>
#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::bus_talkback {

static const char *const TAG = "bus_talkback";
static const uint32_t SINK_OFF_DELAY_MS = 50;  // DAC silent before the sink switches off

void BusTalkbackSpeaker::set_gain_db(float gain_db) {
  this->gain_db_ = gain_db;
  this->gain_ = std::pow(10.0f, gain_db / 20.0f);
}

void BusTalkbackSpeaker::setup() {
  this->enable_output_->turn_off();
  this->buffer_.reserve(1024);
}

void BusTalkbackSpeaker::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Bus talk-back speaker:\n"
                "  Gain: %.1f dB\n"
                "  Max level: %.2f of DAC full scale\n"
                "  Settle time: %u ms\n"
                "  Max on time: %u s",
                this->gain_db_, this->max_level_, (unsigned) this->settle_ms_, (unsigned) (this->max_on_ms_ / 1000));
}

void BusTalkbackSpeaker::set_enabled(bool enabled) {
  if (enabled) {
    if (this->sink_on_)
      return;
    this->off_pending_ = false;
    this->enable_output_->turn_on();
    this->sink_on_ = true;
    this->sink_changed_ms_ = millis();
    ESP_LOGI(TAG, "Current sink ON, audio after %u ms", (unsigned) this->settle_ms_);
  } else {
    if (!this->sink_on_)
      return;
    this->audio_open_.store(false, std::memory_order_release);  // audio stops first
    if (this->output_speaker_ != nullptr && !this->output_speaker_->is_stopped())
      this->output_speaker_->stop();  // drop audio still buffered in the DAC speaker
    this->sink_on_ = false;
    this->off_pending_ = true;
    this->sink_changed_ms_ = millis();
    ESP_LOGI(TAG, "Talk-back closed, current sink OFF");
  }
}

void BusTalkbackSpeaker::loop() {
  const uint32_t now = millis();
  if (this->off_pending_ && now - this->sink_changed_ms_ >= SINK_OFF_DELAY_MS) {
    this->enable_output_->turn_off();
    this->off_pending_ = false;
  }
  if (!this->sink_on_)
    return;
  const uint32_t on_for = now - this->sink_changed_ms_;
  if (on_for >= this->max_on_ms_) {
    ESP_LOGW(TAG, "Maximum on time reached, switching the current sink off");
    this->set_enabled(false);
    return;
  }
  if (!this->audio_open_.load(std::memory_order_acquire) && on_for >= this->settle_ms_) {
    // The DAC speaker may have been stopped when talk-back was closed during this call
    if (this->state_ == speaker::STATE_RUNNING && this->output_speaker_ != nullptr &&
        this->output_speaker_->is_stopped()) {
      this->output_speaker_->set_audio_stream_info(this->audio_stream_info_);
      this->output_speaker_->start();
    }
    this->audio_open_.store(true, std::memory_order_release);
    ESP_LOGI(TAG, "Talk-back audio open");
  }
}

void BusTalkbackSpeaker::start() {
  if (this->output_speaker_ == nullptr)
    return;
  const uint32_t rate = this->audio_stream_info_.get_sample_rate();
  this->fade_step_ = rate > 0 ? 1.0f / (0.02f * static_cast<float>(rate)) : 0.001f;  // 20 ms fade-in
  this->output_speaker_->set_audio_stream_info(this->audio_stream_info_);
  this->output_speaker_->start();
  this->state_ = speaker::STATE_RUNNING;
}

void BusTalkbackSpeaker::stop() {
  if (this->output_speaker_ != nullptr)
    this->output_speaker_->stop();
  this->state_ = speaker::STATE_STOPPED;
}

size_t BusTalkbackSpeaker::play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) {
  if (this->output_speaker_ == nullptr || !this->audio_open_.load(std::memory_order_acquire)) {
    this->was_open_ = false;
    return length;  // talk-back closed: drop the audio, the DAC stays silent
  }
  if (!this->was_open_) {
    this->fade_ = 0.0f;
    this->was_open_ = true;
  }

  const size_t samples = length / 2;
  if (samples == 0)
    return length;
  if (this->buffer_.size() < samples)
    this->buffer_.resize(samples);

  const float volume = this->is_silent_() ? 0.0f : this->volume_;
  const float scale = this->gain_ * volume / 32768.0f;
  const float ceiling = this->max_level_;
  for (size_t i = 0; i < samples; i++) {
    int16_t s;
    std::memcpy(&s, data + 2 * i, 2);
    if (this->fade_ < 1.0f) {
      this->fade_ += this->fade_step_;
      if (this->fade_ > 1.0f)
        this->fade_ = 1.0f;
    }
    const float y = ceiling * std::tanh(static_cast<float>(s) * scale * this->fade_ / ceiling);
    this->buffer_[i] = static_cast<int16_t>(std::lrint(y * 32767.0f));
  }
  return this->output_speaker_->play(reinterpret_cast<const uint8_t *>(this->buffer_.data()), samples * 2,
                                     ticks_to_wait);
}

}  // namespace esphome::bus_talkback

#endif
