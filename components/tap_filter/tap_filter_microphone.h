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

/// Microphone that cleans up the Siedle bus tap: 32-bit mono (bus) or stereo (bus, sink-current reference) in,
/// 16-bit mono out.
/// DC block -> [echo canceller] -> mains notches -> high-pass -> low-pass -> click mute -> gain -> tanh soft limiter.
/// Echo canceller: Espressif ESP-SR AEC (afe_aec, the same engine and calls as n-IA-hane's esp_aec component),
/// bus = "microphone", sink current = "reference". It works on frames (ESP-SR chunk size), so with it enabled the
/// output follows the input by one frame.
/// Click mute, purely level based: bus telegrams are ~20 V pulses, far above any speech on the tap.
/// The output is muted while the raw input's 2 ms RMS level is above the threshold (10 ms look-ahead, so the click
/// never reaches it) and until the filtered signal has fallen back below the release level, i.e. the
/// filters have stopped ringing from the pulse. Nothing else is gated.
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
  /// Click mute: raw input above this level (dBFS) mutes the output; 0 disables it.
  void set_click_threshold_db(float db) { this->click_threshold_db_ = db; }
  /// Click mute ends once the filtered signal (before gain) has fallen below this level (dBFS).
  void set_click_release_db(float db) { this->click_release_db_ = db; }
  /// Source is stereo: channel 0 = bus, channel 1 = sink current (echo reference).
  void set_echo_cancel(bool on) { this->echo_cancel_ = on; }
  /// ESP-SR afe_type (0 SR, 1 VC, 3 FD) and afe_mode (0 low cost, 1 high performance), filter length 1-8.
  void set_echo_cancel_mode(int type, int cost) {
    this->aec_type_ = type;
    this->aec_cost_ = cost;
  }
  void set_echo_cancel_filter_length(int n) { this->aec_filter_length_ = n; }

 protected:
  void design_(uint32_t sample_rate);
  void process_audio_(const microphone::AudioCapture &capture);
  /// Everything after the echo canceller for one sample; loud = raw input above the click threshold.
  int16_t finish_sample_(float y, bool loud);

  microphone::MicrophoneSource *source_;
  std::vector<Biquad> chain_;
  std::vector<uint8_t> output_buffer_;
  uint32_t designed_rate_{0};

  float dc_r_{0.992f}, dc_x1_{0}, dc_y1_{0};
  float ref_x1_{0}, ref_y1_{0};  // DC blocker of the echo reference
  bool echo_cancel_{false};
  volatile bool reset_pending_{false};

  // ESP-SR AEC: one frame of interleaved [bus, reference] int16 in, bus out
  void *aec_handle_{nullptr};
  int aec_type_{3};  // AFE_TYPE_FD
  int aec_cost_{0};  // AFE_MODE_LOW_COST
  int aec_filter_length_{4};
  size_t aec_frame_{0};
  size_t aec_fill_{0};
  int16_t *aec_in_{nullptr};
  int16_t *aec_out_{nullptr};
  std::vector<uint8_t> aec_loud_;  // click-detector state per sample of the pending frame

  volatile float gain_lin_{177.8f};
  float gain_db_{45.0f};
  float high_pass_{150.0f};
  float low_pass_{6000.0f};
  float mains_{50.0f};
  float notch_q_{15.0f};
  uint8_t harmonics_{7};

  // Click mute (bus telegrams): look-ahead delay so the mute is in place before the click reaches the output
  float click_threshold_db_{-8.0f};
  float click_release_db_{-58.0f};
  float click_threshold_power_{0.158f};
  float click_power_{0.0f};       // 2 ms running mean square of the DC-blocked raw input
  float click_power_coef_{0.031f};
  float click_threshold_{0.0398f};
  float click_release_{0.00056f};
  bool clicking_{false};
  uint32_t clicking_samples_{0};
  uint32_t click_max_samples_{12800};  // safety: never stay muted longer than 800 ms after the last click
  float env_{0.0f}, env_release_{0.994f};
  uint32_t mute_remaining_{0};
  float mute_gain_{1.0f};
  float mute_down_{0.06f}, mute_up_{0.002f};
  std::vector<float> delay_;
  size_t delay_pos_{0};

  uint8_t active_listeners_{0};
};

}  // namespace esphome::tap_filter

#endif  // USE_ESP32
