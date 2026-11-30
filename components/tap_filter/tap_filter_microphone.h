#pragma once

#ifdef USE_ESP32

#include "esphome/components/audio/audio.h"
#include "esphome/components/microphone/microphone.h"
#include "esphome/components/microphone/microphone_source.h"
#include "esphome/core/component.h"

#include <cmath>
#include <vector>

namespace esphome::tap_filter {

/// One 2nd-order IIR section, transposed direct form II, coefficients normalised (a0 = 1).
struct Biquad {
  float b0{1}, b1{0}, b2{0}, a1{0}, a2{0};
  float z1{0}, z2{0};
  inline float run(float x) {
    const float y = this->b0 * x + this->z1;
    this->z1 = this->b1 * x - this->a1 * y + this->z2;
    this->z2 = this->b2 * x - this->a2 * y;
    return y;
  }
};

/// Microphone that cleans up the Siedle bus tap: 32-bit mono in, 16-bit mono out.
/// DC block -> mains notches -> high-pass -> low-pass -> gain -> tanh soft limiter.
/// Runs in the source microphone's data callback (its task); no buffer or task of its own.
class TapFilterMicrophone final : public Component, public microphone::Microphone {
 public:
  explicit TapFilterMicrophone(microphone::MicrophoneSource *source) : source_(source) {}

  void setup() override;
  void loop() override;
  void dump_config() override;

  void start() override;
  void stop() override;

  /// Can be changed at runtime (e.g. from a number entity).
  void set_gain_db(float gain_db) {
    this->gain_db_ = gain_db;
    this->gain_lin_ = std::pow(10.0f, gain_db / 20.0f);
  }
  float get_gain_db() const { return this->gain_db_; }

  void set_high_pass(float hz) { this->high_pass_ = hz; }
  void set_low_pass(float hz) { this->low_pass_ = hz; }
  void set_mains_frequency(float hz) { this->mains_ = hz; }
  void set_notch_harmonics(uint8_t n) { this->harmonics_ = n; }
  void set_notch_q(float q) { this->notch_q_ = q; }

 protected:
  void design_(uint32_t sample_rate);
  void process_audio_(const microphone::AudioCapture &capture);

  microphone::MicrophoneSource *source_;
  std::vector<Biquad> chain_;
  std::vector<uint8_t> output_buffer_;
  uint32_t designed_rate_{0};

  float dc_r_{0.992f}, dc_x1_{0}, dc_y1_{0};

  volatile float gain_lin_{177.8f};
  float gain_db_{45.0f};
  float high_pass_{150.0f};
  float low_pass_{6000.0f};
  float mains_{50.0f};
  float notch_q_{15.0f};
  uint8_t harmonics_{7};

  uint8_t active_listeners_{0};
};

}  // namespace esphome::tap_filter

#endif  // USE_ESP32
