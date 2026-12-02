#pragma once

#ifdef USE_ESP32

#include <atomic>
#include <cstdint>
#include <vector>

#include "esphome/components/output/binary_output.h"
#include "esphome/components/speaker/speaker.h"
#include "esphome/core/component.h"

namespace esphome::bus_talkback {

/// Wrapper speaker for a bus current-sink talk-back stage.
/// Audio is passed to the DAC speaker only while the sink is enabled and its bias has settled;
/// otherwise it is dropped and the DAC stays silent. Fixed gain, tanh soft limiter at max_level.
/// set_enabled() must be called from the main loop (automations / lambdas).
class BusTalkbackSpeaker : public Component, public speaker::Speaker {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;

  size_t play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) override;
  size_t play(const uint8_t *data, size_t length) override { return this->play(data, length, 0); }

  void start() override;
  void stop() override;
  void finish() override { this->stop(); }
  bool has_buffered_data() const override {
    return this->output_speaker_ != nullptr && this->output_speaker_->has_buffered_data();
  }

  void set_output_speaker(speaker::Speaker *speaker) { this->output_speaker_ = speaker; }
  void set_enable_output(output::BinaryOutput *output) { this->enable_output_ = output; }
  void set_gain_db(float gain_db);
  void set_max_level(float max_level) { this->max_level_ = max_level; }
  void set_settle_ms(uint32_t ms) { this->settle_ms_ = ms; }
  void set_max_on_ms(uint32_t ms) { this->max_on_ms_ = ms; }

  /// Switch the bus current sink on or off. Audio passes once the bias has settled.
  void set_enabled(bool enabled);
  bool is_enabled() const { return this->sink_on_; }

 protected:
  speaker::Speaker *output_speaker_{nullptr};
  output::BinaryOutput *enable_output_{nullptr};

  float gain_db_{10.0f};
  float gain_{3.162f};
  float max_level_{0.6f};
  uint32_t settle_ms_{300};
  uint32_t max_on_ms_{300000};

  // main loop state
  bool sink_on_{false};
  bool off_pending_{false};
  uint32_t sink_changed_ms_{0};

  // shared with the audio task
  std::atomic<bool> audio_open_{false};

  // audio task state
  bool was_open_{false};
  float fade_{0.0f};
  float fade_step_{0.001f};
  std::vector<int16_t> buffer_;
};

}  // namespace esphome::bus_talkback

#endif
