from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.types import ConfigType

from .. import (
    CONF_DIF,
    CONF_MBUS_ID,
    DUMP_PUBLISHER,
    DUMP_TAG,
    RECORD,
    RECORD_PUBLISHER,
    RECORD_SCHEMA,
    mbus_ns,
    record_key,
    validate_record_matcher,
)

DEPENDENCIES = ["mbus"]

CONF_BIT = "bit"

# Bytes of the binary integers by data field, the low nibble of the DIF (EN 13757-3:2018, Table 4)
_INTEGER_BYTES = {0x1: 1, 0x2: 2, 0x3: 3, 0x4: 4, 0x6: 6, 0x7: 8}


def _validate_bit(config: ConfigType) -> ConfigType:
    """Reject a bit the record cannot have."""
    dif = config[CONF_DIF]
    if dif & 0x0F == 0x5:
        raise cv.Invalid(
            f"dif 0x{dif:02X} is a real number, which has no bits to test",
            path=[CONF_DIF],
        )
    if (size := _INTEGER_BYTES.get(dif & 0x0F)) is not None and config[CONF_BIT] >= (
        size * 8
    ):
        raise cv.Invalid(
            f"dif 0x{dif:02X} is a record of {size * 8} bits: bit is at most {size * 8 - 1}",
            path=[CONF_BIT],
        )
    return config


CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema()
    .extend(RECORD_SCHEMA)
    .extend({cv.Required(CONF_BIT): cv.int_range(min=0, max=63)}),
    validate_record_matcher,
    _validate_bit,
)


async def to_code(config: ConfigType) -> None:
    var = parent_ref(await binary_sensor.new_binary_sensor(config))
    hub = await cg.get_variable(config[CONF_MBUS_ID])
    key = record_key(config)
    RECORD_PUBLISHER.add(
        hub, mbus_ns.publish_binary_sensor(RECORD, key, config[CONF_BIT], var)
    )
    DUMP_PUBLISHER.add(
        hub, mbus_ns.dump_binary_sensor(DUMP_TAG, var, key, config[CONF_BIT])
    )
