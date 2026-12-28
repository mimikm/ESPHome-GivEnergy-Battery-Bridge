import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
)

from . import CONF_GIVENERGY_BMS_ID, GivEnergyBms

DEPENDENCIES = ["givenergy_bms"]

UNIT_AMPERE_HOURS = "Ah"


def _v(decimals):
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_VOLT,
        accuracy_decimals=decimals,
        device_class=DEVICE_CLASS_VOLTAGE,
        state_class=STATE_CLASS_MEASUREMENT,
    )


def _a(decimals=2):
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_AMPERE,
        accuracy_decimals=decimals,
        device_class=DEVICE_CLASS_CURRENT,
        state_class=STATE_CLASS_MEASUREMENT,
    )


def _t():
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_CELSIUS,
        accuracy_decimals=1,
        device_class=DEVICE_CLASS_TEMPERATURE,
        state_class=STATE_CLASS_MEASUREMENT,
    )


def _pct(device_class=None):
    kw = {"device_class": device_class} if device_class else {}
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_PERCENT,
        accuracy_decimals=0,
        state_class=STATE_CLASS_MEASUREMENT,
        **kw,
    )


def _ah():
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_AMPERE_HOURS,
        accuracy_decimals=2,
        state_class=STATE_CLASS_MEASUREMENT,
    )


def _diag(icon="mdi:numeric"):
    return sensor.sensor_schema(
        icon=icon,
        accuracy_decimals=0,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    )


SENSORS = {
    "voltage": _v(2),
    "current": _a(2),
    "power": sensor.sensor_schema(
        unit_of_measurement=UNIT_WATT,
        accuracy_decimals=0,
        device_class=DEVICE_CLASS_POWER,
        state_class=STATE_CLASS_MEASUREMENT,
    ),
    "state_of_charge": _pct(DEVICE_CLASS_BATTERY),
    "bms_state_of_charge": _pct(DEVICE_CLASS_BATTERY),
    "state_of_health": _pct(),
    "temperature": _t(),
    "temperature_max": _t(),
    "temperature_min": _t(),
    "cell_voltage_max": _v(3),
    "cell_voltage_min": _v(3),
    "cell_voltage_delta": _v(3),
    "full_capacity": _ah(),
    "design_capacity": _ah(),
    "remaining_capacity": _ah(),
    "cycles": sensor.sensor_schema(
        icon="mdi:battery-sync",
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
    ),
    "charge_current_limit": _a(1),
    "discharge_current_limit": _a(1),
    "charge_voltage_limit": _v(1),
    "discharge_voltage_limit": _v(1),
    "pack_current_limit": _a(1),
    "pack_charge_limit": _a(1),
    "pack_discharge_limit": _a(1),
    "status_bits": _diag("mdi:list-status"),
    "alarm_bits": _diag("mdi:alert-circle-outline"),
    "poll_timeouts": _diag("mdi:timer-alert-outline"),
}

CELL_KEYS = [f"cell_voltage_{i:02d}" for i in range(1, 17)]
SENSOR_TEMP_KEYS = [f"sensor_temperature_{i}" for i in range(1, 6)]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_GIVENERGY_BMS_ID): cv.use_id(GivEnergyBms),
        **{cv.Optional(key): schema for key, schema in SENSORS.items()},
        **{cv.Optional(key): _v(3) for key in CELL_KEYS},
        **{cv.Optional(key): _t() for key in SENSOR_TEMP_KEYS},
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_GIVENERGY_BMS_ID])
    for key in SENSORS:
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(getattr(parent, f"set_{key}_sensor")(sens))
    for index, key in enumerate(CELL_KEYS):
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(parent.set_cell_voltage_sensor(index, sens))
    for index, key in enumerate(SENSOR_TEMP_KEYS):
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(parent.set_sensor_temperature_sensor(index, sens))
