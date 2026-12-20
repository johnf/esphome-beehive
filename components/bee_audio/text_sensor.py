"""
Bee Audio Text Sensor Platform

Exposes the hive and queen states as text sensors.
Hive states: quiet, humming, no_colony
Queen states: not_heard, tooting, quacking, tooting_and_quacking
"""

import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv

from . import BeeAudioComponent

DEPENDENCIES = ["bee_audio"]

CONF_BEE_AUDIO_ID = "bee_audio_id"
CONF_HIVE_STATE = "hive_state"
CONF_QUEEN_STATE = "queen_state"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_BEE_AUDIO_ID): cv.use_id(BeeAudioComponent),
        cv.Optional(CONF_HIVE_STATE): text_sensor.text_sensor_schema(),
        cv.Optional(CONF_QUEEN_STATE): text_sensor.text_sensor_schema(),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_BEE_AUDIO_ID])

    if hive_state := config.get(CONF_HIVE_STATE):
        sens = await text_sensor.new_text_sensor(hive_state)
        cg.add(parent.set_hive_state_sensor(sens))

    if queen_state := config.get(CONF_QUEEN_STATE):
        sens = await text_sensor.new_text_sensor(queen_state)
        cg.add(parent.set_queen_state_sensor(sens))
