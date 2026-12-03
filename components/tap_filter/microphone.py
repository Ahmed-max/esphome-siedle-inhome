"""tap_filter microphone: cleans up the Siedle bus tap audio on the ESP.

Takes 32-bit audio from another microphone and outputs 16-bit mono. Mono = bus only.
With echo_cancel: stereo source, channel 0 = bus, channel 1 = sink current (talk-back reference);
Espressif's ESP-SR AEC (afe_aec, same engine and calls as n-IA-hane's esp_aec) runs after the DC block,
bus as "microphone", sink current as "reference". Then:
DC block -> mains-hum notches (fundamental + harmonics) -> 2nd-order high-pass
-> 2nd-order low-pass -> click mute (bus telegrams) -> gain -> soft limiter (tanh).
Defaults are the "gentle" setting chosen by listening tests (README §5.5).
"""
import esphome.codegen as cg
from esphome.components import audio, microphone
from esphome.components.esp32 import add_idf_component
import esphome.config_validation as cv
from esphome.const import CONF_CHANNELS, CONF_ID, CONF_MICROPHONE, PLATFORM_ESP32
from esphome.types import ConfigType

from . import tap_filter_ns

AUTO_LOAD = ["audio"]
DEPENDENCIES = ["microphone"]

CONF_GAIN = "gain"
CONF_HIGH_PASS = "high_pass"
CONF_LOW_PASS = "low_pass"
CONF_MAINS_FREQUENCY = "mains_frequency"
CONF_NOTCH_HARMONICS = "notch_harmonics"
CONF_NOTCH_Q = "notch_q"
CONF_CLICK_THRESHOLD = "click_threshold"
CONF_CLICK_RELEASE = "click_release"
CONF_ECHO_CANCEL = "echo_cancel"
CONF_ECHO_CANCEL_MODE = "echo_cancel_mode"
CONF_ECHO_CANCEL_FILTER_LENGTH = "echo_cancel_filter_length"

# ESP-SR afe_type / afe_mode (esp_afe_config.h). Low-cost variants only: the high-performance ones need a large
# contiguous DMA-capable internal block. fd/voip include ESP-SR's non-linear residual echo suppression; sr does not.
AEC_MODES = {
    "fd_low_cost": (3, 0),
    "voip_low_cost": (1, 0),
    "sr_low_cost": (0, 0),
}

TapFilterMicrophone = tap_filter_ns.class_(
    "TapFilterMicrophone", cg.Component, microphone.Microphone
)


def _set_stream_limits(config: ConfigType) -> ConfigType:
    audio.set_stream_limits(
        min_bits_per_sample=16,
        max_bits_per_sample=16,
        min_channels=1,
        max_channels=1,
    )(config)
    return config


def _validate_channels(config: ConfigType) -> ConfigType:
    channels = config[CONF_MICROPHONE][CONF_CHANNELS]
    if config[CONF_ECHO_CANCEL] and len(channels) != 2:
        raise cv.Invalid("echo_cancel needs two source channels: [bus, sink current], e.g. channels: [0, 1]")
    if not config[CONF_ECHO_CANCEL] and len(channels) != 1:
        raise cv.Invalid("two source channels are only used with echo_cancel: true")
    return config


CONFIG_SCHEMA = cv.All(
    microphone.MICROPHONE_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(TapFilterMicrophone),
            cv.Required(CONF_MICROPHONE): microphone.microphone_source_schema(
                min_bits_per_sample=32,
                max_bits_per_sample=32,
                min_channels=1,
                max_channels=2,
            ),
            cv.Optional(CONF_GAIN, default=20.0): cv.float_range(min=0.0, max=70.0),
            cv.Optional(CONF_HIGH_PASS, default=150.0): cv.float_range(min=20.0, max=1000.0),
            cv.Optional(CONF_LOW_PASS, default=6000.0): cv.float_range(min=1000.0, max=7900.0),
            cv.Optional(CONF_MAINS_FREQUENCY, default=50): cv.one_of(50, 60, int=True),
            cv.Optional(CONF_NOTCH_HARMONICS, default=7): cv.int_range(min=0, max=12),
            cv.Optional(CONF_NOTCH_Q, default=15.0): cv.float_range(min=1.0, max=100.0),
            # Mute bus telegram clicks: 2 ms RMS level of the raw input in dBFS, 0 disables
            cv.Optional(CONF_CLICK_THRESHOLD, default=-8.0): cv.float_range(min=-60.0, max=0.0),
            # Mute ends when the filtered signal (before gain) is back below this level, dBFS
            cv.Optional(CONF_CLICK_RELEASE, default=-58.0): cv.float_range(min=-90.0, max=-20.0),
            # Stereo source: channel 0 = bus, channel 1 = sink current (echo reference)
            cv.Optional(CONF_ECHO_CANCEL, default=False): cv.boolean,
            cv.Optional(CONF_ECHO_CANCEL_MODE, default="fd_low_cost"): cv.one_of(*AEC_MODES, lower=True),
            # ESP-SR filter length 1-8; 4 is Espressif's recommendation (about a 64 ms echo tail)
            cv.Optional(CONF_ECHO_CANCEL_FILTER_LENGTH, default=4): cv.int_range(min=1, max=8),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_channels,
    cv.only_on([PLATFORM_ESP32]),
    _set_stream_limits,
)

FINAL_VALIDATE_SCHEMA = cv.Schema(
    {
        cv.Required(
            CONF_MICROPHONE
        ): microphone.final_validate_microphone_source_schema("tap_filter"),
    },
    extra=cv.ALLOW_EXTRA,
)


async def to_code(config: ConfigType) -> None:
    mic_source = await microphone.microphone_source_to_code(config[CONF_MICROPHONE])
    var = cg.new_Pvariable(config[CONF_ID], mic_source)
    await cg.register_component(var, config)
    await microphone.register_microphone(var, config)

    cg.add(var.set_gain_db(config[CONF_GAIN]))
    cg.add(var.set_high_pass(config[CONF_HIGH_PASS]))
    cg.add(var.set_low_pass(config[CONF_LOW_PASS]))
    cg.add(var.set_mains_frequency(config[CONF_MAINS_FREQUENCY]))
    cg.add(var.set_notch_harmonics(config[CONF_NOTCH_HARMONICS]))
    cg.add(var.set_notch_q(config[CONF_NOTCH_Q]))
    cg.add(var.set_click_threshold_db(config[CONF_CLICK_THRESHOLD]))
    cg.add(var.set_click_release_db(config[CONF_CLICK_RELEASE]))
    cg.add(var.set_echo_cancel(config[CONF_ECHO_CANCEL]))
    if config[CONF_ECHO_CANCEL]:
        aec_type, aec_cost = AEC_MODES[config[CONF_ECHO_CANCEL_MODE]]
        cg.add(var.set_echo_cancel_mode(aec_type, aec_cost))
        cg.add(var.set_echo_cancel_filter_length(config[CONF_ECHO_CANCEL_FILTER_LENGTH]))
        # same esp-sr version as n-IA-hane's esp_aec (full-duplex AEC fixes of the 2.x line)
        add_idf_component(name="espressif/esp-sr", ref="2.6.0")
