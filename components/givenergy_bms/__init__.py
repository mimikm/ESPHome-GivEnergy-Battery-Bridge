"""GivEnergy LV battery (inverter port) -> Pylon LV CAN converter for ESPHome."""

from esphome import pins
import esphome.codegen as cg
from esphome.components import canbus, uart
import esphome.config_validation as cv
from esphome.const import CONF_ADDRESS, CONF_FLOW_CONTROL_PIN, CONF_ID

CODEOWNERS = ["@mimikm"]
DEPENDENCIES = ["uart"]
MULTI_CONF = False

CONF_GIVENERGY_BMS_ID = "givenergy_bms_id"
CONF_CANBUS_ID = "canbus_id"
CONF_FAST_POLL_INTERVAL = "fast_poll_interval"
CONF_CELLS_POLL_INTERVAL = "cells_poll_interval"
CONF_SUMMARY_POLL_INTERVAL = "summary_poll_interval"
CONF_INFO_POLL_INTERVAL = "info_poll_interval"
CONF_REPLY_TIMEOUT = "reply_timeout"
CONF_STALE_TIMEOUT = "stale_timeout"
CONF_CAN_INTERVAL = "can_interval"
CONF_CAN_SILENCE_TIMEOUT = "can_silence_timeout"
CONF_READ_PACK_LIMITS = "read_pack_limits"
CONF_SOC_SOURCE = "soc_source"
CONF_SEND_DISCHARGE_VOLTAGE = "send_discharge_voltage"
CONF_LIMITS = "limits"

givenergy_bms_ns = cg.esphome_ns.namespace("givenergy_bms")
GivEnergyBms = givenergy_bms_ns.class_(
    "GivEnergyBms", cg.PollingComponent, uart.UARTDevice
)
proto_ns = givenergy_bms_ns.namespace("proto")
SocSource = proto_ns.enum("SocSource", is_class=True)
SOC_SOURCES = {"inverter": SocSource.INVERTER, "bms": SocSource.BMS}


# Absolute limits for a 16-cell LiFePO4 pack. The firmware applies them again
# (HARD_* in givenergy_proto.h).
MAX_CURRENT_A = 100


def _mv(low, high):
    """Accepts 3.45V, 3450mV or a bare number of millivolts."""

    def validator(value):
        if isinstance(value, str):
            v = value.strip().lower().replace(" ", "")
            if v.endswith("mv"):
                value = cv.float_(v[:-2])
            elif v.endswith("v"):
                value = cv.float_(v[:-1]) * 1000
            else:
                value = cv.float_(v)
        return cv.int_range(min=low, max=high)(round(value))

    return validator


def _amps(value):
    if isinstance(value, str) and value.strip().lower().endswith("a"):
        value = value.strip()[:-1]
    return cv.float_range(min=0, max=MAX_CURRENT_A)(cv.float_(value))


def _volts(low, high):
    def validator(value):
        if isinstance(value, str) and value.strip().lower().endswith("v"):
            value = value.strip()[:-1]
        return cv.float_range(min=low, max=high)(cv.float_(value))

    return validator


def _temperature(low, high):
    return cv.All(cv.temperature, cv.float_range(min=low, max=high))


def _always_true(value):
    if not cv.boolean(value):
        raise cv.Invalid(
            "the pack's own limits are always obeyed; this can no longer be turned off"
        )
    return True


def _period(low, high):
    return cv.All(
        cv.positive_time_period_milliseconds,
        cv.Range(
            min=cv.TimePeriod(milliseconds=low), max=cv.TimePeriod(milliseconds=high)
        ),
    )


def _validate_limits(config):
    if not config["charge_taper_start"] < config["charge_stop"]:
        raise cv.Invalid("charge_taper_start must be below charge_stop")
    if not config["charge_resume"] < config["charge_stop"]:
        raise cv.Invalid("charge_resume must be below charge_stop")
    if not config["discharge_stop"] < config["discharge_taper_start"]:
        raise cv.Invalid("discharge_stop must be below discharge_taper_start")
    if not config["discharge_resume"] > config["discharge_stop"]:
        raise cv.Invalid("discharge_resume must be above discharge_stop")
    if not (
        config["charge_min_temperature"]
        < config["charge_full_temperature"]
        <= config["charge_max_temperature"]
    ):
        raise cv.Invalid(
            "need charge_min_temperature < charge_full_temperature <= charge_max_temperature"
        )
    return config


LIMITS_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Optional("cells", default=16): cv.one_of(16, int=True),
            cv.Optional("max_charge_current", default="25A"): _amps,
            cv.Optional("max_discharge_current", default="25A"): _amps,
            cv.Optional("charge_voltage_per_cell", default="3.45V"): _volts(3.30, 3.55),
            cv.Optional("discharge_voltage_per_cell", default="3.00V"): _volts(2.80, 3.20),
            cv.Optional("charge_taper_start", default="3400mV"): _mv(3300, 3550),
            cv.Optional("charge_stop", default="3550mV"): _mv(3350, 3600),
            cv.Optional("charge_resume", default="3380mV"): _mv(3200, 3500),
            cv.Optional("discharge_taper_start", default="3100mV"): _mv(2850, 3300),
            cv.Optional("discharge_stop", default="2950mV"): _mv(2800, 3200),
            cv.Optional("discharge_resume", default="3150mV"): _mv(2900, 3300),
            cv.Optional("charge_min_temperature", default=2.0): _temperature(0, 20),
            cv.Optional("charge_full_temperature", default=10.0): _temperature(5, 30),
            cv.Optional("charge_max_temperature", default=45.0): _temperature(30, 50),
            cv.Optional("discharge_min_temperature", default=-10.0): _temperature(-20, 20),
            cv.Optional("discharge_max_temperature", default=55.0): _temperature(30, 60),
            cv.Optional("use_pack_limits", default=True): _always_true,
            cv.Optional("force_charge_on_empty", default=False): cv.boolean,
        }
    ),
    _validate_limits,
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(GivEnergyBms),
            # Slots 2..5 are only read to make sure they are empty.
            cv.Optional(CONF_ADDRESS, default=1): cv.one_of(1, int=True),
            cv.Optional(CONF_FLOW_CONTROL_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_CANBUS_ID): cv.use_id(canbus.CanbusComponent),
            cv.Optional(
                CONF_FAST_POLL_INTERVAL, default="250ms"
            ): _period(200, 1000),
            cv.Optional(
                CONF_CELLS_POLL_INTERVAL, default="2s"
            ): _period(1000, 5000),
            cv.Optional(
                CONF_SUMMARY_POLL_INTERVAL, default="10s"
            ): _period(5000, 60000),
            cv.Optional(
                CONF_INFO_POLL_INTERVAL, default="60s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_REPLY_TIMEOUT, default="300ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(
                    min=cv.TimePeriod(milliseconds=150),
                    max=cv.TimePeriod(milliseconds=2000),
                ),
            ),
            cv.Optional(
                CONF_STALE_TIMEOUT, default="3s"
            ): _period(2000, 10000),
            cv.Optional(
                CONF_CAN_INTERVAL, default="1s"
            ): _period(500, 2000),
            cv.Optional(
                CONF_CAN_SILENCE_TIMEOUT, default="15s"
            ): _period(12000, 30000),
            cv.Optional(CONF_READ_PACK_LIMITS, default=True): _always_true,
            cv.Optional(CONF_SOC_SOURCE, default="inverter"): cv.enum(
                SOC_SOURCES, lower=True
            ),
            cv.Optional(CONF_SEND_DISCHARGE_VOLTAGE, default=False): cv.boolean,
            cv.Optional(CONF_LIMITS, default={}): LIMITS_SCHEMA,
        }
    )
    .extend(cv.polling_component_schema("5s"))
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "givenergy_bms",
    baud_rate=9600,
    require_tx=True,
    require_rx=True,
    data_bits=8,
    parity="NONE",
    stop_bits=1,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    cg.add(var.set_address(config[CONF_ADDRESS]))
    if CONF_FLOW_CONTROL_PIN in config:
        pin = await cg.gpio_pin_expression(config[CONF_FLOW_CONTROL_PIN])
        cg.add(var.set_flow_control_pin(pin))
    if CONF_CANBUS_ID in config:
        cg.add_define("USE_GIVENERGY_BMS_CAN")
        bus = await cg.get_variable(config[CONF_CANBUS_ID])
        cg.add(var.set_canbus(bus))

    cg.add(var.set_fast_poll_interval(config[CONF_FAST_POLL_INTERVAL]))
    cg.add(var.set_cells_poll_interval(config[CONF_CELLS_POLL_INTERVAL]))
    cg.add(var.set_summary_poll_interval(config[CONF_SUMMARY_POLL_INTERVAL]))
    cg.add(var.set_info_poll_interval(config[CONF_INFO_POLL_INTERVAL]))
    cg.add(var.set_reply_timeout(config[CONF_REPLY_TIMEOUT]))
    cg.add(var.set_stale_timeout(config[CONF_STALE_TIMEOUT]))
    cg.add(var.set_can_interval(config[CONF_CAN_INTERVAL]))
    cg.add(var.set_can_silence_timeout(config[CONF_CAN_SILENCE_TIMEOUT]))
    cg.add(var.set_read_pack_limits(config[CONF_READ_PACK_LIMITS]))
    cg.add(var.set_soc_source(config[CONF_SOC_SOURCE]))
    cg.add(var.set_send_discharge_voltage(config[CONF_SEND_DISCHARGE_VOLTAGE]))

    lim = config[CONF_LIMITS]
    cg.add(var.set_cells(lim["cells"]))
    cg.add(var.set_max_charge_current(lim["max_charge_current"]))
    cg.add(var.set_max_discharge_current(lim["max_discharge_current"]))
    cg.add(var.set_charge_voltage_per_cell(lim["charge_voltage_per_cell"]))
    cg.add(var.set_discharge_voltage_per_cell(lim["discharge_voltage_per_cell"]))
    cg.add(var.set_charge_taper_start(lim["charge_taper_start"]))
    cg.add(var.set_charge_stop(lim["charge_stop"]))
    cg.add(var.set_charge_resume(lim["charge_resume"]))
    cg.add(var.set_discharge_taper_start(lim["discharge_taper_start"]))
    cg.add(var.set_discharge_stop(lim["discharge_stop"]))
    cg.add(var.set_discharge_resume(lim["discharge_resume"]))
    cg.add(var.set_charge_min_temperature(lim["charge_min_temperature"]))
    cg.add(var.set_charge_full_temperature(lim["charge_full_temperature"]))
    cg.add(var.set_charge_max_temperature(lim["charge_max_temperature"]))
    cg.add(var.set_discharge_min_temperature(lim["discharge_min_temperature"]))
    cg.add(var.set_discharge_max_temperature(lim["discharge_max_temperature"]))
    cg.add(var.set_use_pack_limits(lim["use_pack_limits"]))
    cg.add(var.set_force_charge_on_empty(lim["force_charge_on_empty"]))
