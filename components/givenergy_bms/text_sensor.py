import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_GIVENERGY_BMS_ID, GivEnergyBms

DEPENDENCIES = ["givenergy_bms"]

TEXT_SENSORS = {
    "serial_number": text_sensor.text_sensor_schema(
        icon="mdi:identifier", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
    ),
    "firmware": text_sensor.text_sensor_schema(
        icon="mdi:chip", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
    ),
    "charge_state": text_sensor.text_sensor_schema(icon="mdi:battery-arrow-up"),
    "discharge_state": text_sensor.text_sensor_schema(icon="mdi:battery-arrow-down"),
    "safety_state": text_sensor.text_sensor_schema(icon="mdi:shield-check"),
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_GIVENERGY_BMS_ID): cv.use_id(GivEnergyBms),
        **{cv.Optional(key): schema for key, schema in TEXT_SENSORS.items()},
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_GIVENERGY_BMS_ID])
    for key in TEXT_SENSORS:
        if key in config:
            sens = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(parent, f"set_{key}_text_sensor")(sens))
