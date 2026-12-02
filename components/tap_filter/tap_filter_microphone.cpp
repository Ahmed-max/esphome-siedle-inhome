#include "tap_filter_microphone.h"

#ifdef USE_ESP32

#include "esphome/core/log.h"

#include <algorithm>
#include <cstring>

namespace esphome::tap_filter {

static const char *const TAG = "tap_filter";

// Largest chunk we expect from the I2S microphone; reserved up front so the audio task never allocates
static constexpr size_t RESERVE_BYTES = 4096;
static constexpr float PI_F = 3.14159265358979f;

// RBJ audio-EQ cookbook sections
static Biquad make_section(float b0, float b1, float b2, float a0, float a1, float a2) {
  Biquad s;
  s.b0 = b0 / a0;
  s.b1 = b1 / a0;
  s.b2 = b2 / a0;
  s.a1 = a1 / a0;
  s.a2 = a2 / a0;
  return s;
}

static Biquad notch(float f0, float q, float fs) {
  const float w0 = 2.0f * PI_F * f0 / fs, cs = std::cos(w0), alpha = std::sin(w0) / (2.0f * q);
  return make_section(1.0f, -2.0f * cs, 1.0f, 1.0f + alpha, -2.0f * cs, 1.0f - alpha);
}

static Biquad high_pass(float f0, float fs) {  // Butterworth (Q = 1/sqrt2)
  const float w0 = 2.0f * PI_F * f0 / fs, cs = std::cos(w0), alpha = std::sin(w0) / (2.0f * 0.70710678f);
  return make_section((1.0f + cs) / 2.0f, -(1.0f + cs), (1.0f + cs) / 2.0f, 1.0f + alpha, -2.0f * cs, 1.0f - alpha);
}

static Biquad low_pass(float f0, float fs) {  // Butterworth (Q = 1/sqrt2)
  const float w0 = 2.0f * PI_F * f0 / fs, cs = std::cos(w0), alpha = std::sin(w0) / (2.0f * 0.70710678f);
  return make_section((1.0f - cs) / 2.0f, 1.0f - cs, (1.0f - cs) / 2.0f, 1.0f + alpha, -2.0f * cs, 1.0f - alpha);
}

void TapFilterMicrophone::design_(uint32_t sample_rate) {
  const float fs = static_cast<float>(sample_rate);
  this->chain_.clear();
  for (uint8_t k = 1; k <= this->harmonics_; k++) {
    const float f = this->mains_ * k;
    if (f < fs * 0.45f)
      this->chain_.push_back(notch(f, this->notch_q_, fs));
  }
  this->chain_.push_back(high_pass(this->high_pass_, fs));
  if (this->low_pass_ < fs * 0.49f)
    this->chain_.push_back(low_pass(this->low_pass_, fs));
  this->dc_r_ = std::exp(-2.0f * PI_F * 20.0f / fs);
  this->dc_x1_ = this->dc_y1_ = 0.0f;

  // Click mute: 10 ms look-ahead, 1 ms fade out, 10 ms fade in, 10 ms envelope release
  this->click_threshold_ = this->click_threshold_db_ < 0.0f ? std::pow(10.0f, this->click_threshold_db_ / 20.0f) : 2.0f;
  this->click_release_ = std::pow(10.0f, this->click_release_db_ / 20.0f);
  this->click_threshold_power_ = this->click_threshold_ * this->click_threshold_;
  this->click_power_coef_ = 1.0f - std::exp(-1.0f / (0.002f * fs));
  this->click_max_samples_ = sample_rate * 8 / 10;
  this->env_release_ = std::exp(-1.0f / (0.010f * fs));
  this->mute_down_ = 1.0f - std::exp(-1.0f / (0.001f * fs));
  this->mute_up_ = 1.0f - std::exp(-1.0f / (0.010f * fs));
  this->delay_.assign(std::max<size_t>(1, sample_rate / 100), 0.0f);
  this->delay_pos_ = 0;
  this->env_ = 0.0f;
  this->click_power_ = 0.0f;
  this->clicking_ = false;
  this->clicking_samples_ = 0;
  this->mute_remaining_ = 0;
  this->mute_gain_ = 1.0f;

  this->designed_rate_ = sample_rate;
}

void TapFilterMicrophone::setup() {
  const audio::AudioStreamInfo src = this->source_->get_audio_stream_info();
  this->audio_stream_info_ = audio::AudioStreamInfo(16, 1, src.get_sample_rate());
  this->chain_.reserve(this->harmonics_ + 2);
  this->design_(src.get_sample_rate());
  this->output_buffer_.reserve(RESERVE_BYTES);

  this->source_->add_data_callback([this](const microphone::AudioCapture &capture) { this->process_audio_(capture); });
  this->disable_loop();
}

void TapFilterMicrophone::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Tap Filter Microphone:\n"
                "  Gain: %.1f dB\n"
                "  High-pass: %.0f Hz, Low-pass: %.0f Hz\n"
                "  Mains notch: %.0f Hz x %u harmonics, Q %.1f\n"
                "  Sections: %u\n"
                "  Click mute: above %.0f dBFS, release below %.0f dBFS%s",
                this->gain_db_, this->high_pass_, this->low_pass_, this->mains_, this->harmonics_, this->notch_q_,
                (unsigned) this->chain_.size(), this->click_threshold_db_, this->click_release_db_,
                this->click_threshold_db_ < 0.0f ? "" : " (disabled)");
}

void TapFilterMicrophone::start() {
  if (this->is_failed() || this->active_listeners_ == UINT8_MAX)
    return;
  ++this->active_listeners_;
  this->enable_loop();
}

void TapFilterMicrophone::stop() {
  if (this->active_listeners_ == 0)
    return;
  --this->active_listeners_;
  this->enable_loop();
}

void TapFilterMicrophone::loop() {
  if (this->active_listeners_ == 0) {
    if (this->state_ != microphone::STATE_STOPPED) {
      this->source_->stop();
      this->state_ = microphone::STATE_STOPPED;
    }
    this->disable_loop();
    return;
  }
  switch (this->state_) {
    case microphone::STATE_STOPPED:
      this->source_->start();
      this->state_ = microphone::STATE_STARTING;
      break;
    case microphone::STATE_STARTING:
      if (this->source_->is_running())
        this->state_ = microphone::STATE_RUNNING;
      break;
    case microphone::STATE_RUNNING:
      if (!this->source_->is_running())
        this->state_ = microphone::STATE_STARTING;
      break;
    case microphone::STATE_STOPPING:
      break;
  }
}

void TapFilterMicrophone::process_audio_(const microphone::AudioCapture &capture) {
  const audio::AudioStreamInfo &info = capture.stream_info;
  if (info.get_bits_per_sample() != 32 || info.get_channels() != 1)
    return;  // the schema only allows 32-bit mono
  if (info.get_sample_rate() != this->designed_rate_)
    this->design_(info.get_sample_rate());

  const size_t samples = capture.data.size() / 4;
  this->output_buffer_.resize(samples * 2);
  const uint8_t *in = capture.data.data();
  int16_t *out = reinterpret_cast<int16_t *>(this->output_buffer_.data());
  const float gain = this->gain_lin_;

  for (size_t i = 0; i < samples; i++) {
    int32_t s;
    std::memcpy(&s, in + 4 * i, 4);
    const float x = static_cast<float>(s) * (1.0f / 2147483648.0f);
    float y = x - this->dc_x1_ + this->dc_r_ * this->dc_y1_;  // DC blocker
    this->dc_x1_ = x;
    this->dc_y1_ = y;
    // Short-term power (2 ms) of the unfiltered input: bus telegrams are ~15 dB above the loudest speech
    // on this measure, while single speech peaks come much closer to a plain peak detector.
    this->click_power_ += this->click_power_coef_ * (y * y - this->click_power_);
    for (auto &section : this->chain_)
      y = section.run(y);

    // Click mute, level based: start when the raw short-term level is above the threshold, end when the filtered
    // signal has settled below the release level. Applied to the audio 10 ms later (look-ahead).
    const float ay = std::fabs(y);
    this->env_ = ay > this->env_ ? ay : this->env_ * this->env_release_;
    if (this->click_power_ > this->click_threshold_power_) {
      this->clicking_ = true;
      this->clicking_samples_ = 0;
    } else if (this->clicking_) {
      if (this->env_ < this->click_release_ || ++this->clicking_samples_ > this->click_max_samples_)
        this->clicking_ = false;
    }
    if (this->clicking_) {
      this->mute_remaining_ = static_cast<uint32_t>(this->delay_.size()) + 1;
    } else if (this->mute_remaining_ > 0) {
      this->mute_remaining_--;
    }
    const float target = this->mute_remaining_ > 0 ? 0.0f : 1.0f;
    this->mute_gain_ += (target - this->mute_gain_) * (target < this->mute_gain_ ? this->mute_down_ : this->mute_up_);
    const float delayed = this->delay_[this->delay_pos_];
    this->delay_[this->delay_pos_] = y;
    if (++this->delay_pos_ >= this->delay_.size())
      this->delay_pos_ = 0;

    const float z = std::tanh(delayed * gain * this->mute_gain_) * 0.95f;  // soft limiter, never clips
    out[i] = static_cast<int16_t>(std::lrintf(z * 32767.0f));
  }

  this->publish_audio_(this->output_buffer_, this->audio_stream_info_, capture.capture_time_us);
}

}  // namespace esphome::tap_filter

#endif  // USE_ESP32
