# esphome-siedle-inhome

ESPHome components for listening to a **Siedle In-Home bus** (2-wire, Ta/Tb) intercom with an ESP32.

## `tap_filter` microphone

The audio on the Siedle In-Home bus is tiny (a few mV) and sits under strong 50 Hz mains hum. `tap_filter` is a microphone platform that takes the raw audio from an ADC microphone (for example a PCM1808 on `i2s_audio`) and outputs clean, normal-level 16-bit audio, so any microphone consumer (`sound_level`, voice/VoIP components, `on_data`) can use it directly.

Signal chain, all in the source microphone's task, no extra buffers or tasks:

1. DC blocker (~20 Hz)
2. Mains hum notches: fundamental and harmonics (default 50 Hz × 7)
3. 2nd-order Butterworth high-pass (default 150 Hz)
4. 2nd-order Butterworth low-pass (default 6 kHz)
5. Click mute, purely level based: bus telegrams (~20 V pulses) are far louder than any speech on the tap. When the 2 ms RMS level of the raw input goes above `click_threshold`, the output is muted, and a 10 ms look-ahead means the click never reaches it. The output comes back as soon as the filtered signal has fallen below `click_release`, which is when the filters have stopped ringing from the pulse. There is no noise gate: everything else passes untouched.
6. Gain (default 20 dB), adjustable at runtime
7. `tanh` soft limiter: nothing ever clips hard

Input: 32-bit mono. Output: 16-bit mono at the source's sample rate, 10 ms later than the input because of the look-ahead.

### Usage

```yaml
external_components:
  - source: github://Ahmed-max/esphome-siedle-inhome
    components: [tap_filter]

microphone:
  - platform: i2s_audio
    id: bus_audio_raw
    i2s_audio_id: i2s_bus
    adc_type: external
    i2s_din_pin: GPIO12
    pdm: false
    sample_rate: 16000
    bits_per_sample: 32bit
    channel: left

  - platform: tap_filter
    id: bus_audio
    microphone:
      microphone: bus_audio_raw
      bits_per_sample: 32
      channels: 0
    gain: 20            # dB, 0-70
    high_pass: 150      # Hz
    low_pass: 6000      # Hz
    mains_frequency: 50 # 50 or 60
    notch_harmonics: 7  # 0 disables the notches
    notch_q: 15
    click_threshold: -8   # dBFS, 2 ms RMS of the raw input; 0 disables the click mute
    click_release: -58   # dBFS of the filtered signal before gain
```

Change the gain at runtime, for example from a number entity:

```yaml
number:
  - platform: template
    name: Door audio gain
    unit_of_measurement: dB
    min_value: 0
    max_value: 70
    step: 1
    initial_value: 20
    optimistic: true
    restore_value: true
    on_value:
      - lambda: id(bus_audio).set_gain_db(x);
```

### Options

| Option | Default | Range | |
|---|---|---|---|
| `microphone` | required | | Source microphone (32-bit, 1 channel) |
| `gain` | 20 | 0–70 dB | Digital gain before the limiter |
| `high_pass` | 150 | 20–1000 Hz | Butterworth, 12 dB/octave |
| `low_pass` | 6000 | 1000–7900 Hz | Butterworth, 12 dB/octave; skipped above 0.49 × sample rate |
| `mains_frequency` | 50 | 50 / 60 | Hum fundamental |
| `notch_harmonics` | 7 | 0–12 | Number of notches (f, 2f, 3f, …) |
| `notch_q` | 15 | 1–100 | Notch sharpness |
| `click_threshold` | −8 | −60–0 dBFS | 2 ms RMS level of the raw input that triggers the click mute; 0 disables it |
| `click_release` | −58 | −90 to −20 dBFS | Mute ends when the filtered signal (before gain) is back below this level. A safety cap ends it after 800 ms at most |

### Background

The defaults were chosen by listening tests on a real Siedle In-Home bus (BFS 850-02 indoor station). The tap was a capacitively coupled, diode-clamped connection to Ta, with Tb as ground, into a PCM1808 ADC. With a flat ADC input (see below), normal door-station speech reads about −30 dBFS peak / −45 dBFS RMS, loud speech up to −9 dBFS peak, and bus telegrams clip at 0 dBFS. On a 2 ms RMS measure the telegrams are about 15 dB above the loudest speech, which is what the click mute keys on. The filtered noise floor is about −68 dBFS.

**PCM1808 breakout modules:** some cheap modules (e.g. TENSTAR purple) have a 10k + ceramic capacitor RC low-pass at about 240 Hz on each input. It makes bus audio quiet and muffled. Remove the two small ceramic capacitors next to the "103" resistors behind the input electrolytics.

**Safety:** the In-Home bus is a building-wide ~28 V bus. Connect only through a proper high-impedance, AC-coupled tap, and never short Ta/Tb.

## `bus_talkback` speaker

A wrapper speaker that puts call audio onto the bus through a current-sink talk-back stage (for example an LM358 + BC547 closed-loop sink whose bias is switched by a GPIO and whose audio comes from a PCM5102A DAC). Use it as the `speaker` of a VoIP component.

- Audio only reaches the DAC while the sink is enabled **and** its bias has settled (`settle_time`); otherwise it is dropped and the DAC stays silent.
- Fixed `gain` and a `tanh` soft limiter at `max_level` (fraction of DAC full scale) cap the bus current.
- The sink (`enable_output`) is never on longer than `max_on_time`.
- Switch it from automations: `id(talkback).set_enabled(true)` / `set_enabled(false)`.

```yaml
speaker:
  - platform: i2s_audio
    id: dac
    i2s_audio_id: i2s_dac
    dac_type: external
    i2s_dout_pin: GPIO13
    channel: mono
    sample_rate: 16000
    bits_per_sample: 16bit
    buffer_duration: 100ms
  - platform: bus_talkback
    id: talkback
    output_speaker: dac
    enable_output: tx_enable   # gpio output switching the sink bias
    gain: 10                   # dB
    max_level: 0.6             # of DAC full scale
    settle_time: 300ms
    max_on_time: 5min
```

Input: 16-bit mono at the output speaker's sample rate.

## License

MIT, see [LICENSE](LICENSE).
