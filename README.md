# esphome-siedle-inhome

ESPHome components for listening to a **Siedle In-Home bus** (2-wire, Ta/Tb) intercom with an ESP32.

## `tap_filter` microphone

The audio on the Siedle In-Home bus is tiny (a few mV) and sits under strong 50 Hz mains hum. `tap_filter` is a microphone platform that takes the raw audio from an ADC microphone (for example a PCM1808 on `i2s_audio`) and outputs clean, normal-level 16-bit audio, so any microphone consumer (`sound_level`, voice/VoIP components, `on_data`) can use it directly.

Signal chain, all in the source microphone's task, no extra buffers or tasks:

1. DC blocker (~20 Hz)
2. Mains hum notches: fundamental and harmonics (default 50 Hz × 7)
3. 2nd-order Butterworth high-pass (default 150 Hz)
4. 2nd-order Butterworth low-pass (default 6 kHz)
5. Click mute, purely level based: bus telegrams (~20 V pulses) are far louder than any speech on the tap. When the raw input goes above `click_threshold`, the output is muted, and a 10 ms look-ahead means the click never reaches it. The output comes back as soon as the filtered signal has fallen below `click_release`, which is when the filters have stopped ringing from the pulse. There is no noise gate: everything else passes untouched.
6. Gain (default 45 dB), adjustable at runtime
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
    gain: 45            # dB, 0-70
    high_pass: 150      # Hz
    low_pass: 6000      # Hz
    mains_frequency: 50 # 50 or 60
    notch_harmonics: 7  # 0 disables the notches
    notch_q: 15
    click_threshold: -28  # dBFS of the raw input; 0 disables the click mute
    click_release: -65   # dBFS of the filtered signal before gain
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
    initial_value: 45
    optimistic: true
    restore_value: true
    on_value:
      - lambda: id(bus_audio).set_gain_db(x);
```

### Options

| Option | Default | Range | |
|---|---|---|---|
| `microphone` | required | | Source microphone (32-bit, 1 channel) |
| `gain` | 45 | 0–70 dB | Digital gain before the limiter |
| `high_pass` | 150 | 20–1000 Hz | Butterworth, 12 dB/octave |
| `low_pass` | 6000 | 1000–7900 Hz | Butterworth, 12 dB/octave; skipped above 0.49 × sample rate |
| `mains_frequency` | 50 | 50 / 60 | Hum fundamental |
| `notch_harmonics` | 7 | 0–12 | Number of notches (f, 2f, 3f, …) |
| `notch_q` | 15 | 1–100 | Notch sharpness |
| `click_threshold` | −28 | −60–0 dBFS | Raw input level that triggers the click mute; 0 disables it |
| `click_release` | −65 | −90 to −20 dBFS | Mute ends when the filtered signal (before gain) is back below this level. A safety cap ends it after 800 ms at most |

### Background

The defaults were chosen by listening tests on a real Siedle In-Home bus (BFS 850-02 indoor station). The tap was a capacitively coupled, diode-clamped connection to Ta, with Tb as ground, into a PCM1808 ADC. Door-station speech measured roughly 0.3–3 mV on the bus. The noise was dominated by 50/150 Hz hum, with the speech band about 10–30 dB above the background. Analog gain does not help there, because the hum is already part of the bus audio, so filtering and gain are done digitally.

**Safety:** the In-Home bus is a building-wide ~28 V bus. Connect only through a proper high-impedance, AC-coupled tap, and never short Ta/Tb.

## License

MIT, see [LICENSE](LICENSE).
