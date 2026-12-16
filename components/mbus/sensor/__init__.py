from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.types import ConfigType

from .. import (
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

CONFIG_SCHEMA = cv.All(
    sensor.sensor_schema().extend(RECORD_SCHEMA),
    validate_record_matcher,
)


async def to_code(config: ConfigType) -> None:
    var = parent_ref(await sensor.new_sensor(config))
    hub = await cg.get_variable(config[CONF_MBUS_ID])
    key = record_key(config)
    RECORD_PUBLISHER.add(hub, mbus_ns.publish_sensor(RECORD, key, var))
    DUMP_PUBLISHER.add(hub, mbus_ns.dump_sensor(DUMP_TAG, var, key))
