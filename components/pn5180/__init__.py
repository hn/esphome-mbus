from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import nfc
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_INVERTED,
    CONF_IRQ_PIN,
    CONF_NAME,
    CONF_NUMBER,
    CONF_ON_TAG,
    CONF_ON_TAG_REMOVED,
    CONF_RESET_PIN,
    CONF_UID,
)
from esphome.core import CORE
from esphome.cpp_generator import MockObj
import esphome.final_validate as fv
from esphome.types import ConfigType

AUTO_LOAD = ["nfc"]
CODEOWNERS = ["@hn"]
DOMAIN = "pn5180"
MULTI_CONF = True

CONF_RX_GAIN = "rx_gain"
CONF_RX_MIN_LEVEL = "rx_min_level"

# Gain of the receiver in dB, and the value of the register field for it
RX_GAINS = {33: 0, 40: 1, 50: 2, 57: 3}

ISO15693_UID_SIZE = 8
ISO14443A_UID_SIZES = (4, 7, 10)

pn5180_ns = cg.esphome_ns.namespace("pn5180")
PN5180 = pn5180_ns.class_("PN5180", cg.PollingComponent, nfc.Nfcc)

# The chip has no other host interface than SPI; the bus is split off as with the other readers (pn5180_spi)
PN5180_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(PN5180),
        cv.Required(CONF_RESET_PIN): pins.gpio_output_pin_schema,
        cv.Optional(CONF_IRQ_PIN): pins.internal_gpio_input_pin_schema,
        # Without these the receiver runs with the settings the chip loads for each protocol
        cv.Optional(CONF_RX_GAIN): cv.All(cv.decibel, cv.one_of(*RX_GAINS, float=True)),
        cv.Optional(CONF_RX_MIN_LEVEL): cv.int_range(min=0, max=15),
        cv.Optional(CONF_ON_TAG): automation.validate_automation({}),
        cv.Optional(CONF_ON_TAG_REMOVED): automation.validate_automation({}),
    }
).extend(cv.polling_component_schema("1s"))


def final_validate_nfc_binary_sensors(config: ConfigType) -> ConfigType:
    # A uid has to be one this reader can find; ndef_contains and tag_id need no check
    for entry in fv.platform_entries(
        domain="binary_sensor", platform="nfc", match={"nfcc_id": config[CONF_ID]}
    ):
        name = entry.get(CONF_NAME) or entry[CONF_ID]
        if CONF_UID not in entry:
            continue
        parts = entry[CONF_UID].upper().split("-")
        if (size := len(parts)) in ISO14443A_UID_SIZES:
            continue
        if size != ISO15693_UID_SIZE:
            raise cv.Invalid(
                f"The nfc binary sensor '{name}' has a uid of {size} bytes: the tags a pn5180 finds "
                f"have 4, 7 or 10 (ISO 14443 A) or {ISO15693_UID_SIZE} (ISO 15693, E0-...)"
            )
        # The driver has the UID most significant byte first, which is E0 with ISO 15693; many apps show it reversed
        if parts[0] != "E0":
            hint = (
                f", reversed it is {'-'.join(reversed(parts))}"
                if parts[-1] == "E0"
                else ""
            )
            raise cv.Invalid(
                f"The nfc binary sensor '{name}' has a uid of 8 bytes that does not start with E0: "
                f"the UID of every ISO 15693 tag does{hint}"
            )
    return config


_TAG_ARGS = [(cg.std_string, "x"), (nfc.NfcTagConstRef, "tag")]

_AUTOMATION_LISTS = (
    automation.AutomationList(CONF_ON_TAG, "PN5180_ON_TAG_COUNT", _TAG_ARGS),
    automation.AutomationList(
        CONF_ON_TAG_REMOVED, "PN5180_ON_TAG_REMOVED_COUNT", _TAG_ARGS
    ),
)


def validate_irq_pin(config: ConfigType) -> ConfigType:
    if CORE.is_esp8266 and config.get(CONF_IRQ_PIN, {}).get(CONF_NUMBER) == 16:
        raise cv.Invalid("GPIO16 has no interrupt", path=[CONF_IRQ_PIN])
    # The driver reads from the chip whether the pin is active high or low
    if config.get(CONF_IRQ_PIN, {}).get(CONF_INVERTED):
        raise cv.Invalid(
            "The polarity of the pin is read from the chip: remove inverted",
            path=[CONF_IRQ_PIN, CONF_INVERTED],
        )
    return config


async def setup_pn5180(var: MockObj, config: ConfigType) -> None:
    await cg.add_pin(var.set_reset_pin, config[CONF_RESET_PIN])
    await cg.add_pin(var.set_irq_pin, config.get(CONF_IRQ_PIN))
    gain = config.get(CONF_RX_GAIN)
    level = config.get(CONF_RX_MIN_LEVEL)
    if gain is not None or level is not None:
        # A reader without the options carries no code for them
        cg.add_define("USE_PN5180_RECEIVER_OPTIONS")
        if gain is not None:
            cg.add(var.set_rx_gain(RX_GAINS[int(gain)]))
        cg.add_optional(var.set_rx_min_level, level)
    await automation.build_automation_lists(var, config, _AUTOMATION_LISTS)
