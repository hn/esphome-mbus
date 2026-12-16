from esphome import pins
import esphome.codegen as cg
from esphome.components import pn5180, spi
import esphome.config_validation as cv
from esphome.const import CONF_BUSY_PIN
from esphome.types import ConfigType

AUTO_LOAD = ["pn5180"]
CODEOWNERS = ["@hn"]
DEPENDENCIES = ["spi"]
DOMAIN = "pn5180_spi"
MULTI_CONF = True

pn5180_spi_ns = cg.esphome_ns.namespace("pn5180_spi")
PN5180Spi = pn5180_spi_ns.class_("PN5180Spi", pn5180.PN5180, spi.SPIDevice)

CONFIG_SCHEMA = cv.All(
    pn5180.PN5180_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(PN5180Spi),
            # The chip holds BUSY while it works on a frame
            cv.Required(CONF_BUSY_PIN): pins.gpio_input_pin_schema,
        }
    ).extend(spi.spi_device_schema(cs_pin_required=True)),
    pn5180.validate_irq_pin,
)

FINAL_VALIDATE_SCHEMA = cv.All(
    spi.final_validate_device_schema(DOMAIN, require_miso=True, require_mosi=True),
    pn5180.final_validate_nfc_binary_sensors,
)


async def to_code(config: ConfigType) -> None:
    var = await spi.new_spi_component(config)
    await cg.add_pin(var.set_busy_pin, config[CONF_BUSY_PIN])
    await pn5180.setup_pn5180(var, config)
