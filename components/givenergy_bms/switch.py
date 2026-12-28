import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_CONFIG

from . import CONF_GIVENERGY_BMS_ID, GivEnergyBms, givenergy_bms_ns

DEPENDENCIES = ["givenergy_bms"]

AllowSwitch = givenergy_bms_ns.class_("AllowSwitch", switch.Switch)

CONF_ALLOW_CHARGE = "allow_charge"
CONF_ALLOW_DISCHARGE = "allow_discharge"


def _schema(icon):
    return switch.switch_schema(
        AllowSwitch,
        icon=icon,
        entity_category=ENTITY_CATEGORY_CONFIG,
        default_restore_mode="RESTORE_DEFAULT_OFF",
    )


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_GIVENERGY_BMS_ID): cv.use_id(GivEnergyBms),
        cv.Optional(CONF_ALLOW_CHARGE): _schema("mdi:battery-plus"),
        cv.Optional(CONF_ALLOW_DISCHARGE): _schema("mdi:battery-minus"),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_GIVENERGY_BMS_ID])
    if CONF_ALLOW_CHARGE in config:
        sw = await switch.new_switch(config[CONF_ALLOW_CHARGE], True)
        await cg.register_parented(sw, parent)
        cg.add(parent.set_allow_charge_switch(sw))
    if CONF_ALLOW_DISCHARGE in config:
        sw = await switch.new_switch(config[CONF_ALLOW_DISCHARGE], False)
        await cg.register_parented(sw, parent)
        cg.add(parent.set_allow_discharge_switch(sw))
