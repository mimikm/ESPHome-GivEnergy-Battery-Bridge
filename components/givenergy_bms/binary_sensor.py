import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_BATTERY_CHARGING,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_PROBLEM,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from . import CONF_GIVENERGY_BMS_ID, GivEnergyBms

DEPENDENCIES = ["givenergy_bms"]


def _plain(icon):
    return binary_sensor.binary_sensor_schema(icon=icon)


def _problem():
    return binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_PROBLEM)


def _conn():
    return binary_sensor.binary_sensor_schema(
        device_class=DEVICE_CLASS_CONNECTIVITY,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    )


BINARY_SENSORS = {
    "online": _conn(),
    "charge_ready": _plain("mdi:battery-arrow-up-outline"),
    "discharge_ready": _plain("mdi:battery-arrow-down-outline"),
    "charging": binary_sensor.binary_sensor_schema(
        device_class=DEVICE_CLASS_BATTERY_CHARGING
    ),
    "charge_enabled": _plain("mdi:battery-plus-outline"),
    "discharge_enabled": _plain("mdi:battery-minus-outline"),
    "force_charge": _plain("mdi:battery-alert-variant-outline"),
    "alarm_full": _problem(),
    "alarm_empty": _problem(),
    "alarm_overcurrent": _problem(),
    "alarm_temperature": _problem(),
    "can_active": _conn(),
    "inverter_heartbeat": _conn(),
    "inverter_link": _conn(),
    "safety_block": _problem(),
    "limit_exceeded": _problem(),
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_GIVENERGY_BMS_ID): cv.use_id(GivEnergyBms),
        **{cv.Optional(key): schema for key, schema in BINARY_SENSORS.items()},
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_GIVENERGY_BMS_ID])
    for key in BINARY_SENSORS:
        if key in config:
            sens = await binary_sensor.new_binary_sensor(config[key])
            cg.add(getattr(parent, f"set_{key}_binary_sensor")(sens))
