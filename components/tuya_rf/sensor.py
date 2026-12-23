import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_SIGNAL_STRENGTH,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_DECIBEL,
    UNIT_DECIBEL_MILLIWATT,
)

from . import CONF_RECEIVER_ID, TuyaRfComponent

DEPENDENCIES = ["tuya_rf"]

CONF_NOISE_FLOOR = "noise_floor"
CONF_SNR = "snr"

LEVEL_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_DECIBEL_MILLIWATT,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_RECEIVER_ID): cv.use_id(TuyaRfComponent),
        cv.Optional(CONF_SIGNAL_STRENGTH): LEVEL_SCHEMA,
        cv.Optional(CONF_NOISE_FLOOR): LEVEL_SCHEMA,
        cv.Optional(CONF_SNR): sensor.sensor_schema(
            unit_of_measurement=UNIT_DECIBEL,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_RECEIVER_ID])
    if CONF_SIGNAL_STRENGTH in config:
        cg.add(parent.set_signal_strength_sensor(await sensor.new_sensor(config[CONF_SIGNAL_STRENGTH])))
    if CONF_SNR in config:
        cg.add(parent.set_snr_sensor(await sensor.new_sensor(config[CONF_SNR])))
    if CONF_NOISE_FLOOR in config:
        cg.add(parent.set_noise_floor_sensor(await sensor.new_sensor(config[CONF_NOISE_FLOOR])))
