"""bus_talkback speaker: plays call audio onto the Siedle bus through a current-sink stage.

A wrapper speaker in front of the DAC speaker that feeds the talk-back current sink:
- audio only passes while the sink is enabled AND its bias has settled (a DAC signal with the
  bias off would drive the op-amp input below ground);
- fixed gain and a tanh soft limiter cap the level (`max_level` of DAC full scale);
- the sink is switched by `enable_output` and is never on longer than `max_on_time`.
Enable/disable it from automations with `id(...).set_enabled(true/false)`.
"""
import esphome.codegen as cg
from esphome.components import audio, output, speaker
import esphome.config_validation as cv
from esphome.const import (
    CONF_BITS_PER_SAMPLE,
    CONF_ID,
    CONF_NUM_CHANNELS,
    CONF_OUTPUT_SPEAKER,
    CONF_SAMPLE_RATE,
    PLATFORM_ESP32,
)
from esphome.core.entity_helpers import inherit_property_from
from esphome.types import ConfigType

from . import bus_talkback_ns

AUTO_LOAD = ["audio"]
DEPENDENCIES = ["output"]

CONF_ENABLE_OUTPUT = "enable_output"
CONF_GAIN = "gain"
CONF_MAX_LEVEL = "max_level"
CONF_SETTLE_TIME = "settle_time"
CONF_MAX_ON_TIME = "max_on_time"

BusTalkbackSpeaker = bus_talkback_ns.class_(
    "BusTalkbackSpeaker", cg.Component, speaker.Speaker
)


def _set_stream_limits(config: ConfigType) -> ConfigType:
    audio.set_stream_limits(
        min_bits_per_sample=16,
        max_bits_per_sample=16,
        min_channels=1,
        max_channels=1,
    )(config)
    return config


def _final_validate(config: ConfigType) -> None:
    inherit_property_from(CONF_NUM_CHANNELS, CONF_OUTPUT_SPEAKER)(config)
    inherit_property_from(CONF_SAMPLE_RATE, CONF_OUTPUT_SPEAKER)(config)
    inherit_property_from(CONF_BITS_PER_SAMPLE, CONF_OUTPUT_SPEAKER)(config)
    audio.final_validate_audio_schema(
        "bus_talkback",
        audio_device=CONF_OUTPUT_SPEAKER,
        bits_per_sample=config.get(CONF_BITS_PER_SAMPLE),
        channels=config.get(CONF_NUM_CHANNELS),
        sample_rate=config.get(CONF_SAMPLE_RATE),
    )(config)


CONFIG_SCHEMA = cv.All(
    speaker.SPEAKER_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(BusTalkbackSpeaker),
            cv.Required(CONF_OUTPUT_SPEAKER): cv.use_id(speaker.Speaker),
            cv.Required(CONF_ENABLE_OUTPUT): cv.use_id(output.BinaryOutput),
            cv.Optional(CONF_GAIN, default=10.0): cv.float_range(min=-20.0, max=30.0),
            cv.Optional(CONF_MAX_LEVEL, default=0.6): cv.float_range(min=0.05, max=1.0),
            cv.Optional(
                CONF_SETTLE_TIME, default="300ms"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(
                CONF_MAX_ON_TIME, default="5min"
            ): cv.positive_time_period_milliseconds,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on([PLATFORM_ESP32]),
    _set_stream_limits,
)

FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await speaker.register_speaker(var, config)

    out_spk = await cg.get_variable(config[CONF_OUTPUT_SPEAKER])
    cg.add(var.set_output_speaker(out_spk))
    enable = await cg.get_variable(config[CONF_ENABLE_OUTPUT])
    cg.add(var.set_enable_output(enable))

    cg.add(var.set_gain_db(config[CONF_GAIN]))
    cg.add(var.set_max_level(config[CONF_MAX_LEVEL]))
    cg.add(var.set_settle_ms(config[CONF_SETTLE_TIME].total_milliseconds))
    cg.add(var.set_max_on_ms(config[CONF_MAX_ON_TIME].total_milliseconds))
