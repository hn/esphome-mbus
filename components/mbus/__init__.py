from dataclasses import dataclass, field
import logging
from typing import Any

from esphome import automation
import esphome.codegen as cg
from esphome.components import cc1101, sx126x, sx127x, uart
from esphome.components.const import CONF_ON_RECEIVE
from esphome.components.sx126x import CONF_SX126X_ID
from esphome.components.sx127x import CONF_SX127X_ID
import esphome.config_validation as cv
from esphome.const import (
    CONF_DATA,
    CONF_ID,
    CONF_ON_ERROR,
    CONF_ON_SUCCESS,
    CONF_ON_TAG,
    CONF_ON_TAG_REMOVED,
    CONF_PLATFORM,
    CONF_STORAGE,
    CONF_UART_ID,
    CONF_UPDATE_INTERVAL,
    PLATFORM_ESP32,
    PLATFORM_ESP8266,
    PLATFORM_HOST,
    PLATFORM_RP2040,
    SCHEDULER_DONT_RUN,
)
from esphome.core import CORE, ID, core_data_accessor
from esphome.cpp_generator import Expression, MockObj, MockObjClass
import esphome.final_validate as fv
from esphome.helpers import IS_MACOS
from esphome.types import ConfigType

_LOGGER = logging.getLogger(__name__)

CODEOWNERS = ["@hn"]
DOMAIN = "mbus"
MULTI_CONF = True

mbus_ns = cg.esphome_ns.namespace("mbus")
MBusComponent = mbus_ns.class_("MBusComponent", cg.PollingComponent)
UartPort = mbus_ns.class_("UartPort")
St25dvPort = mbus_ns.class_("St25dvPort")
St25dvTag = mbus_ns.struct("St25dvTag")
MBusWiredFcb = mbus_ns.struct("MBusWiredFcb")
MBusWiredBus = mbus_ns.struct("MBusWiredBus")
# The reader is a component of its own; only its name is needed here
PN5180 = cg.esphome_ns.namespace("pn5180").class_("PN5180", cg.PollingComponent)

CONF_CI = "ci"
CONF_CONTINUE_ON_ERROR = "continue_on_error"
CONF_DIF = "dif"
CONF_DUMP_RECORDS = "dump_records"
CONF_DECRYPTION_KEY = "decryption_key"
CONF_PARSE_RECORDS = "parse_records"
CONF_COMPACT_FRAMES = "compact_frames"
CONF_FUNCTION = "function"
CONF_MBUS_ID = "mbus_id"
CONF_PN5180_ID = "pn5180_id"
CONF_NFC_PORT_ID = "nfc_port_id"
CONF_MAX_RETRIES = "max_retries"
CONF_MAX_DATAGRAMS = "max_datagrams"
CONF_METER_ID = "meter_id"
CONF_PRIMARY_ADDRESS = "primary_address"
CONF_CC1101_ID = "cc1101_id"
CONF_SECONDARY_ADDRESS = "secondary_address"
CONF_SUBUNIT = "subunit"
CONF_TARIFF = "tariff"
CONF_VIF = "vif"
CONF_VIF_EXT = "vif_ext"
CONF_VIFE = "vife"
CONF_WAIT_FOR_RESPONSE = "wait_for_response"
CONF_WAKEUP_AFTER_IDLE = "wakeup_after_idle"
CONF_WIRED_PORT_ID = "wired_port_id"

SOURCE_KEYS = [
    CONF_CC1101_ID,
    CONF_SX126X_ID,
    CONF_SX127X_ID,
    CONF_UART_ID,
    CONF_PN5180_ID,
]
# The sources with a wired link layer: the instance asks its meter
WIRED_KEYS = (CONF_UART_ID, CONF_PN5180_ID)
_WIRED_NAMES = "uart_id or pn5180_id"


# x and data of a handler are views into buffers the next datagram overwrites
_HANDLER_DATA = "x and data"


def validate_primary_address(value: object) -> int:
    # 0 is the address of unconfigured meters, 1 to 250 are assignable, 254 is answered by every meter
    # (EN 13757-2:2018, 5.7.5)
    value = cv.int_range(min=0, max=254)(value)
    if 251 <= value <= 253:
        raise cv.Invalid(
            "primary_address must be 0 to 250 or 254; use secondary_address to select a meter"
        )
    return value


def validate_source_options(config: ConfigType) -> ConfigType:
    uart_source = CONF_UART_ID in config
    nfc_source = CONF_PN5180_ID in config
    wired = uart_source or nfc_source
    # A wired instance has its meter by its address; the filter is for what a radio hears
    if wired and CONF_METER_ID in config:
        raise cv.Invalid(
            "meter_id is only valid with a radio; a wired meter is selected by its address"
        )
    # The formats of a compact frame are kept per instance, so the instance has to belong to one meter
    if config[CONF_COMPACT_FRAMES] and not wired and CONF_METER_ID not in config:
        raise cv.Invalid("compact_frames requires meter_id")
    # Without the filter every meter in range would be decrypted with the key of one
    if CONF_DECRYPTION_KEY in config and not wired and CONF_METER_ID not in config:
        raise cv.Invalid("decryption_key requires meter_id")
    addresses = [
        key for key in (CONF_PRIMARY_ADDRESS, CONF_SECONDARY_ADDRESS) if key in config
    ]
    if uart_source and len(addresses) != 1:
        raise cv.Invalid(
            "uart_id requires exactly one of primary_address and secondary_address"
        )
    if not wired and addresses:
        raise cv.Invalid(f"{addresses[0]} is only valid with {_WIRED_NAMES}")
    if not wired and CONF_UPDATE_INTERVAL in config:
        raise cv.Invalid(f"update_interval is only valid with {_WIRED_NAMES}")
    if not wired and CONF_MAX_DATAGRAMS in config:
        raise cv.Invalid(f"max_datagrams is only valid with {_WIRED_NAMES}")
    if CONF_WAKEUP_AFTER_IDLE in config:
        if not uart_source:
            raise cv.Invalid("wakeup_after_idle is only valid with uart_id")
        # Every wake-up costs the meter battery, so the interval has to be a decision
        if CONF_UPDATE_INTERVAL not in config:
            raise cv.Invalid(
                "wakeup_after_idle requires update_interval to be set ('never' turns "
                "the cyclic readout off)"
            )
        # The wake-up changes the parity at runtime, which the other UARTs cannot do
        if not (CORE.is_esp32 or CORE.is_esp8266 or CORE.is_host):
            raise cv.Invalid("wakeup_after_idle is only supported on ESP32 and ESP8266")
    if uart_source and CONF_UPDATE_INTERVAL not in config:
        config = {**config, CONF_UPDATE_INTERVAL: cv.update_interval("60s")}
    if nfc_source:
        # Every readout wakes the meter behind the tag, so the interval has to be a decision here as well
        if CONF_UPDATE_INTERVAL not in config:
            raise cv.Invalid(
                "pn5180_id requires update_interval to be set ('never' turns the "
                "cyclic readout off)"
            )
        # One tag belongs to one meter, which answers the address 254 (EN 13757-2:2018, 5.7.5)
        if not addresses:
            config = {**config, CONF_PRIMARY_ADDRESS: 254}
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MBusComponent),
            cv.GenerateID(CONF_WIRED_PORT_ID): cv.declare_id(UartPort),
            cv.GenerateID(CONF_NFC_PORT_ID): cv.declare_id(St25dvPort),
            cv.Optional(CONF_CC1101_ID): cv.use_id(cc1101.CC1101Component),
            cv.Optional(CONF_SX126X_ID): cv.use_id(sx126x.SX126x),
            cv.Optional(CONF_SX127X_ID): cv.use_id(sx127x.SX127x),
            cv.Optional(CONF_UART_ID): cv.use_id(uart.UARTComponent),
            cv.Optional(CONF_PN5180_ID): cv.use_id(PN5180),
            cv.Optional(CONF_MAX_DATAGRAMS): cv.int_range(min=1, max=255),
            cv.Optional(CONF_WAKEUP_AFTER_IDLE): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_PRIMARY_ADDRESS): validate_primary_address,
            cv.Optional(CONF_SECONDARY_ADDRESS): cv.All(
                cv.hex_uint64_t, cv.Range(min=1)
            ),
            cv.Optional(CONF_UPDATE_INTERVAL): cv.update_interval,
            cv.Optional(CONF_DECRYPTION_KEY): cv.bind_key(name="Decryption key"),
            cv.Optional(CONF_METER_ID): cv.All(cv.hex_uint32_t, cv.Range(min=1)),
            cv.Optional(CONF_DUMP_RECORDS, default=False): cv.boolean,
            cv.Optional(CONF_COMPACT_FRAMES, default=False): cv.boolean,
            cv.Optional(CONF_ON_RECEIVE): automation.validate_synchronous_automation(
                "mbus on_receive", _HANDLER_DATA
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    # Decryption needs PSA (ESP32, and on the host from the system mbedtls) or BearSSL (ESP8266, RP2040)
    cv.only_on([PLATFORM_ESP32, PLATFORM_ESP8266, PLATFORM_HOST, PLATFORM_RP2040]),
    cv.has_exactly_one_key(*SOURCE_KEYS),
    cv.has_at_most_one_key(CONF_PRIMARY_ADDRESS, CONF_SECONDARY_ADDRESS),
    validate_source_options,
)

# Records are matched by these fields, and all but function are always compared: a key without vif_ext, vife,
# tariff or subunit matches a record without, and one without storage a record whose storage number is the bit of
# the DIF. function and the lowest bit of storage repeat what the DIF says, so they are never needed, only allowed.
MBusRecordFunction = mbus_ns.enum("MBusRecordFunction", is_class=True)
# In the order of the function field of the DIF (EN 13757-3:2018, Table 7)
RECORD_FUNCTIONS = MBusRecordFunction.options(
    "instantaneous",
    "maximum",
    "minimum",
    "value_during_error",
    prefix="MBUS_RECORD_FUNCTION_",
)

# VIF with its unit as text behind it (EN 13757-3:2018, 6.4.1)
VIF_PLAIN_TEXT = 0x7C
# VIFs whose code is the byte behind them: FBh, FDh and the manufacturer specific EFh and FFh, without the
# extension bit
VIF_EXTENSION_MARKERS = (0x6F, 0x7B, 0x7D, 0x7F)
# The ones a meter hardly ever sends without that byte (EN 13757-3:2018, 6.4.2)
VIF_EXTENSION_EXPECTED = (0x7B, 0x7D)

RECORD_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MBUS_ID): cv.use_id(MBusComponent),
        cv.Required(CONF_DIF): cv.hex_uint8_t,
        cv.Required(CONF_VIF): cv.hex_uint8_t,
        cv.Optional(CONF_VIF_EXT): cv.hex_uint16_t,
        # The combinable VIFEs of the record, none by default. A record has at most 10 VIFEs
        # (EN 13757-3:2018, 6.4.1).
        cv.Optional(CONF_VIFE, default=[]): cv.All(
            cv.ensure_list(cv.hex_uint8_t), cv.Length(max=10)
        ),
        cv.Optional(CONF_STORAGE): cv.uint32_t,
        cv.Optional(CONF_TARIFF): cv.uint32_t,
        cv.Optional(CONF_SUBUNIT): cv.uint32_t,
        cv.Optional(CONF_FUNCTION): cv.enum(RECORD_FUNCTIONS, lower=True),
    }
)


def validate_record_matcher(config: ConfigType) -> ConfigType:
    """Reject a matcher that contradicts itself and so could never match."""
    # A record is matched by its VIF without the extension bit, as the record dump shows it
    vif = config[CONF_VIF]
    if vif & 0x80:
        raise cv.Invalid(
            f"vif is the VIF without its extension bit: use 0x{vif & 0x7F:02X} "
            f"instead of 0x{vif:02X}",
            path=[CONF_VIF],
        )
    # vif_ext is the VIF and the code behind it, both without their extension bit
    if (vif_ext := config.get(CONF_VIF_EXT)) is not None:
        if vif not in VIF_EXTENSION_MARKERS:
            raise cv.Invalid(
                f"vif_ext needs a vif that is extended by the byte behind it "
                f"({', '.join(f'0x{marker:02X}' for marker in VIF_EXTENSION_MARKERS)})",
                path=[CONF_VIF_EXT],
            )
        if vif_ext >> 8 != vif or vif_ext & 0x80:
            raise cv.Invalid(
                f"vif_ext starts with the vif and has no extension bit: use "
                f"0x{vif << 8 | vif_ext & 0x7F:04X} instead of 0x{vif_ext:04X}",
                path=[CONF_VIF_EXT],
            )
    elif vif in VIF_EXTENSION_EXPECTED:
        # Not an error: a meter may send FBh or FDh as the last VIF byte of a record
        _LOGGER.warning(
            "mbus record with vif 0x%02X and no vif_ext: it only matches a record "
            "without a code behind the VIF. Set vif_ext as the record dump shows it.",
            vif,
        )
    # The DIF carries the function field in bits 4 and 5 and the lowest bit of the storage number in bit 6
    # (EN 13757-3:2018, 6.3)
    dif = config[CONF_DIF]
    # Data fields 0h (no data) and 8h (selection for readout) carry no value (Table 4)
    if dif & 0x0F in (0x0, 0x8):
        raise cv.Invalid(
            f"dif 0x{dif:02X} is a record without data: there is nothing to publish",
            path=[CONF_DIF],
        )
    name = tuple(RECORD_FUNCTIONS)[(dif >> 4) & 0x03]
    if CONF_FUNCTION in config and config[CONF_FUNCTION] != name:
        raise cv.Invalid(
            f"dif 0x{dif:02X} says function {name}, which contradicts function "
            f"{config[CONF_FUNCTION]}",
            path=[CONF_FUNCTION],
        )
    if (storage := config.get(CONF_STORAGE)) is not None and storage & 1 != (
        dif >> 6
    ) & 1:
        raise cv.Invalid(
            f"dif 0x{dif:02X} says the storage number is {'odd' if dif & 0x40 else 'even'}, "
            f"which contradicts storage {storage}",
            path=[CONF_STORAGE],
        )
    # A special function (data field Fh) is no record
    if dif & 0x0F == 0x0F:
        raise cv.Invalid(
            f"dif 0x{dif:02X} is a special function, not a record", path=[CONF_DIF]
        )
    # The VIFEs are compared as sent: each one announces the next in bit 7
    vife = config[CONF_VIFE]
    if any(not item & 0x80 for item in vife[:-1]) or (vife and vife[-1] & 0x80):
        fixed = [item | 0x80 for item in vife[:-1]] + [vife[-1] & 0x7F]
        raise cv.Invalid(
            "vife is the list as the record dump shows it, with bit 7 set in every "
            f"entry but the last: use [{', '.join(f'0x{item:02X}' for item in fixed)}]",
            path=[CONF_VIFE],
        )
    # Everything else of the three comes from a DIFE, which the DIF announces in bit 7
    if not dif & 0x80:
        for conf, limit in ((CONF_STORAGE, 1), (CONF_TARIFF, 0), (CONF_SUBUNIT, 0)):
            if config.get(conf, 0) > limit:
                raise cv.Invalid(
                    f"{conf} {config[conf]} needs a DIFE, which dif 0x{dif:02X} does "
                    f"not have: a dif as the record dump shows it has bit 7 set",
                    path=[conf],
                )
    return config


MBusRecord = mbus_ns.struct("MBusRecord")
# State that only some instances have, each in a static buffer of its instance
MBusRadioState = mbus_ns.struct("MBusRadioState")
MBusSecurityState = mbus_ns.struct("MBusSecurityState")
MBusPlainBuffers = mbus_ns.struct("MBusPlainBuffers")
compact_frame_codec_ns = mbus_ns.namespace("compact_frame_codec")
FormatStore = compact_frame_codec_ns.class_("FormatStore")
MBusRecordKey = mbus_ns.struct("MBusRecordKey")

# The sensors of a hub: each one gets every record and says whether it took it
RECORD_PUBLISHER = cg.HubFunction(
    "record",
    cg.bool_,
    [(MBusRecord.const_ref(), "record")],
    define="USE_MBUS_RECORD_PUBLISHER",
)
RECORD = RECORD_PUBLISHER.param("record")
# The dump_config lines of the sensors under the tag of the hub; add with each RECORD_PUBLISHER item
DUMP_PUBLISHER = cg.HubFunction("dump", cg.void, [(cg.const_char_ptr, "log_tag")])
DUMP_TAG = DUMP_PUBLISHER.param("log_tag")

# Optional RECORD_SCHEMA key -> its field and its flag in MBusRecordKey, in the order of the struct
_RECORD_KEY_FIELDS = ((CONF_FUNCTION, "function", "MBUS_RECORD_KEY_FUNCTION"),)


def record_key(config: ConfigType) -> Expression:
    """The MBusRecordKey of the RECORD_SCHEMA fields."""
    values: dict[str, Any] = {}
    flags: list[str] = []
    for conf, member, flag in _RECORD_KEY_FIELDS:
        if (value := config.get(conf)) is not None:
            values[member] = value
            flags.append(flag)
    values["dif"] = dif = config[CONF_DIF]
    values["vif"] = config[CONF_VIF]
    # Always compared; without a DIFE the storage number is bit 6 of the DIF. The struct starts them at 0.
    for conf, member, default in (
        (CONF_STORAGE, "storage", (dif >> 6) & 1),
        (CONF_TARIFF, "tariff", 0),
        (CONF_SUBUNIT, "subunit", 0),
        (CONF_VIF_EXT, "vif_ext", 0),
    ):
        if value := config.get(conf, default):
            values[member] = value
    vife = config[CONF_VIFE]
    values["fields"] = cg.RawExpression(
        " | ".join(f"mbus::{flag}" for flag in flags) or "0"
    )
    if vife:
        values["vife_count"] = len(vife)
        values["vife"] = cg.ArrayInitializer(*vife)
    # Designated initializers have to follow the order of the struct
    order = (
        "storage",
        "tariff",
        "subunit",
        "vif_ext",
        "dif",
        "vif",
        "function",
        "fields",
        "vife_count",
        "vife",
    )
    return cg.StructInitializer(
        MBusRecordKey, *((name, values[name]) for name in order if name in values)
    )


# 8E1 is fixed (EN 13757-2:2018, 5.4), the baud rate is not (5.2). The pins are not claimed: several
# instances may share one bus.
_WIRED_UART_SCHEMA = uart.final_validate_device_schema(
    DOMAIN, uart_bus=CONF_UART_ID, data_bits=8, parity="EVEN", stop_bits=1
)


def _wired_source(config: ConfigType) -> str | None:
    source = config.get(CONF_PN5180_ID) or config.get(CONF_UART_ID)
    return None if source is None else source.id


def _secondary_addresses_overlap(first: int, second: int) -> bool:
    """Whether one meter can match both: a nibble Fh in the identification number and a byte FFh in
    manufacturer, version or device type are wildcards (EN 13757-7:2018, 8.4)."""
    for shift in range(32, 64, 4):
        a, b = (first >> shift) & 0xF, (second >> shift) & 0xF
        if a != b and 0xF not in (a, b):
            return False
    for shift in range(0, 32, 8):
        a, b = (first >> shift) & 0xFF, (second >> shift) & 0xFF
        if a != b and 0xFF not in (a, b):
            return False
    return True


def _final_validate(config: ConfigType) -> ConfigType:
    if (
        CONF_UART_ID not in config
        and CONF_PN5180_ID not in config
        and any(
            target.id == config[CONF_ID].id for target in _get_data().action_targets
        )
    ):
        raise cv.Invalid(
            "mbus.send_nke, mbus.request_ud2 and mbus.send_ud need an instance with "
            f"{_WIRED_NAMES}: a radio only receives"
        )
    # Two selections that can name the same meter keep two FCB sequences for it
    if (secondary := config.get(CONF_SECONDARY_ADDRESS)) is not None:
        source = _wired_source(config)
        for other in fv.full_config.get().get(DOMAIN, []):
            other_secondary = other.get(CONF_SECONDARY_ADDRESS)
            if (
                other_secondary is None
                or other_secondary <= secondary
                or _wired_source(other) != source
                or not _secondary_addresses_overlap(secondary, other_secondary)
            ):
                continue
            _LOGGER.warning(
                "mbus: secondary_address 0x%016X and 0x%016X on the same bus can select "
                "the same meter. Each instance keeps its own FCB sequence for it: a "
                "command of one can be taken as a repetition of the last one of the other.",
                secondary,
                other_secondary,
            )
    # The text of a plain text VIF is not compared, so two entities of one kind with the same key get the
    # same records
    full_config = fv.full_config.get()
    for domain in ("sensor", "binary_sensor", "text_sensor"):
        seen: set[tuple] = set()
        for entity in full_config.get(domain, []):
            if (
                entity.get(CONF_PLATFORM) != DOMAIN
                or entity.get(CONF_MBUS_ID) != config[CONF_ID]
                or entity.get(CONF_VIF) != VIF_PLAIN_TEXT
            ):
                continue
            key = (
                entity[CONF_DIF],
                entity.get(CONF_STORAGE),
                entity.get(CONF_TARIFF),
                entity.get(CONF_SUBUNIT),
                tuple(entity.get(CONF_VIFE, [])),
                entity.get("bit"),
            )
            if key in seen:
                _LOGGER.warning(
                    "mbus: more than one %s of '%s' with vif 0x7C and dif 0x%02X. The text "
                    "behind a plain text VIF (custom_vif in the record dump) is not "
                    "compared: each of them gets every such record.",
                    domain,
                    config[CONF_ID],
                    entity[CONF_DIF],
                )
            seen.add(key)
    # A UART without a clock (tcp_uart) has no character format; the far end of the connection sets it
    uart_id = config.get(CONF_UART_ID)
    if uart_id is not None and not uart.is_unclocked(uart_id):
        _WIRED_UART_SCHEMA(config)
    # A radio without the filter hears every meter in range: fine for a dump, but an entity would show the value
    # of whichever meter was heard last
    if uart_id is None and CONF_PN5180_ID not in config and CONF_METER_ID not in config:
        full_config = fv.full_config.get()
        for domain in ("sensor", "binary_sensor", "text_sensor"):
            for entity in full_config.get(domain, []):
                if (
                    entity.get(CONF_PLATFORM) == DOMAIN
                    and entity.get(CONF_MBUS_ID) == config[CONF_ID]
                ):
                    raise cv.Invalid(
                        f"a {domain} of this instance requires meter_id",
                        path=[CONF_METER_ID],
                    )
    # The tag search of the reader switches its field on, which supplies and wakes the tag in the meter each time.
    # The port searches the tag itself, once per readout.
    if (reader_id := config.get(CONF_PN5180_ID)) is not None:
        reader = fv.get_declaring_config(reader_id)
        if reader[CONF_UPDATE_INTERVAL].total_milliseconds != SCHEDULER_DONT_RUN:
            raise cv.Invalid(
                f"the pn5180 '{reader_id}' of this instance requires 'update_interval: "
                "never': its tag search would wake the meter with every pass",
                path=[CONF_PN5180_ID],
            )
        # Only the tag search of the reader reports tags, and it does not run
        if (
            CONF_ON_TAG in reader
            or CONF_ON_TAG_REMOVED in reader
            or fv.platform_entries(
                domain="binary_sensor", platform="nfc", match={"nfcc_id": reader_id}
            )
        ):
            _LOGGER.warning(
                "The pn5180 '%s' is used by an mbus instance and does not search tags by "
                "itself: its on_tag, on_tag_removed and nfc binary sensors only react to "
                "a component.update of the reader, which wakes the meter",
                reader_id,
            )
    # Instances that share a UART and an address talk to the same meters. That is fine for one meter read in
    # several ways, so it is a hint and no error; with two meters their answers collide.
    if (
        uart_id is not None
        and (address := config.get(CONF_PRIMARY_ADDRESS)) is not None
    ):
        instances = [
            other
            for other in fv.full_config.get()[DOMAIN]
            if other.get(CONF_UART_ID) == uart_id
        ]
        index = next(
            i for i, other in enumerate(instances) if other[CONF_ID] == config[CONF_ID]
        )
        if address == 254 and len(instances) > 1:
            _LOGGER.warning(
                "mbus '%s': primary_address 254 is answered by every meter, and %d "
                "instances use UART '%s'. With more than one meter on the bus their "
                "answers collide.",
                config[CONF_ID],
                len(instances),
                uart_id,
            )
        elif any(
            other.get(CONF_PRIMARY_ADDRESS) == address for other in instances[:index]
        ):
            _LOGGER.warning(
                "mbus '%s': primary_address %d is used by another instance at UART "
                "'%s' as well. Both read the same meter.",
                config[CONF_ID],
                address,
                uart_id,
            )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


MBusResult = mbus_ns.enum("MBusResult", is_class=True)

# Variables of on_receive, on_success and on_error
_HANDLER_ARGS = [
    (MBusResult, "result"),
    (cg.uint8, "ci"),
    (cg.ByteView, "x"),
    (cg.ByteView, "data"),
]


@dataclass
class MBusData:
    # Work buffers for all instances, by what they hold
    shared_buffers: dict[str, MockObj] = field(default_factory=dict)
    # What the ports of one pn5180 remember about the tag in its field, by the ID of the reader
    st25dv_tags: dict[str, MockObj] = field(default_factory=dict)
    # The FCB state of the instances that talk to the same meter: by the way there and the address
    wired_fcbs: dict[tuple, MockObj] = field(default_factory=dict)
    # What the instances on one UART or one reader share, by its ID
    wired_buses: dict[str, MockObj] = field(default_factory=dict)
    # The instances an action sends a datagram with. An ID that is left out is filled in after validation.
    action_targets: list[ID] = field(default_factory=list)


_get_data = core_data_accessor(DOMAIN, MBusData)


def _shared_buffer(
    owner: ID, purpose: str, type_: MockObjClass, size: int | Expression
) -> MockObj:
    """A work buffer for all instances, set up with the first one that needs it.

    Only one instance works on a datagram at a time, and none keeps the buffer beyond its loop() call.
    """
    buffers = _get_data().shared_buffers
    if purpose not in buffers:
        buffers[purpose] = cg.static_buffer(owner, type_, size)
    return buffers[purpose]


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    # Scale, unit and names of the record dump are only built for a configuration that asks for it
    if config[CONF_DUMP_RECORDS]:
        cg.add_define("USE_MBUS_DUMP_RECORDS")
        cg.add(var.set_dump_records(True))
    if (key := config.get(CONF_DECRYPTION_KEY)) is not None:
        cg.add_define("USE_MBUS_DECRYPTION_KEY")
        # On the host the PSA backend comes from the system mbedtls
        if CORE.is_host:
            if IS_MACOS:
                # macOS needs special handling for Homebrew mbedtls
                cg.add_build_flag("-I/opt/homebrew/opt/mbedtls/include")
                cg.add_build_flag("-L/opt/homebrew/opt/mbedtls/lib")
            cg.add_build_flag("-lmbedcrypto")
        security = cg.static_buffer(config[CONF_ID], MBusSecurityState, 1)
        plain = _shared_buffer(config[CONF_ID], "plain", MBusPlainBuffers, 1)
        cg.add(
            var.set_decryption_key(
                security, plain, cg.ArrayInitializer(*bytes.fromhex(key))
            )
        )
    cg.add_optional(var.set_meter_id, config.get(CONF_METER_ID))
    if config[CONF_COMPACT_FRAMES]:
        cg.add_define("USE_MBUS_COMPACT_FRAMES")
        formats = cg.static_buffer(config[CONF_ID], FormatStore, 1)
        records = _shared_buffer(
            config[CONF_ID],
            "compact_records",
            cg.uint8,
            compact_frame_codec_ns.MAX_RECORDS_SIZE,
        )
        cg.add(var.set_compact_formats(formats, records))

    for conf in config.get(CONF_ON_RECEIVE, []):
        await automation.build_callback_automation(
            var,
            "add_on_receive_callback",
            [
                *_HANDLER_ARGS,
                (cg.float_, "rssi"),
                (cg.float_, "freq_offset"),
                (cg.float_, "lqi"),
            ],
            conf,
        )

    # The radio framing is only built for a configuration that has a radio
    if not any(key in config for key in WIRED_KEYS):
        cg.add_define("USE_MBUS_RADIO")
        radio_state = cg.static_buffer(config[CONF_ID], MBusRadioState, 1)
        packet = _shared_buffer(
            config[CONF_ID],
            "radio_packet",
            cg.uint8,
            mbus_ns.MBUS_MAX_RADIO_PACKET_SIZE,
        )
        cg.add(var.set_radio_state(radio_state, packet))
    if CONF_CC1101_ID in config:
        cg.add_define("USE_MBUS_CC1101")
        radio = await cg.get_variable(config[CONF_CC1101_ID])
        cg.add(var.set_radio_cc1101(radio))
    if CONF_SX126X_ID in config:
        cg.add_define("USE_MBUS_SX126X")
        radio = await cg.get_variable(config[CONF_SX126X_ID])
        cg.add(var.set_radio_sx126x(radio))
    if CONF_SX127X_ID in config:
        cg.add_define("USE_MBUS_SX127X")
        radio = await cg.get_variable(config[CONF_SX127X_ID])
        cg.add(var.set_radio_sx127x(radio))
    if CONF_UART_ID in config:
        # The wired link layer, and the UART as its way to the meter
        cg.add_define("USE_MBUS_WIRED")
        cg.add_define("USE_MBUS_WIRED_UART")
        wired_uart = await cg.get_variable(config[CONF_UART_ID])
        # Every instance has a port of its own; the ports of one UART find each other
        port = cg.new_Pvariable(config[CONF_WIRED_PORT_ID], wired_uart)
        cg.add_optional(port.set_wakeup_after_idle, config.get(CONF_WAKEUP_AFTER_IDLE))
        cg.add(var.set_wired_port(port))
    if CONF_PN5180_ID in config:
        # The wired link layer, and the mailbox of the tag in the meter as its way there
        cg.add_define("USE_MBUS_WIRED")
        cg.add_define("USE_MBUS_WIRED_ST25DV")
        reader = await cg.get_variable(config[CONF_PN5180_ID])
        # The instances of one reader see the same tag
        tags = _get_data().st25dv_tags
        reader_id = config[CONF_PN5180_ID].id
        if reader_id not in tags:
            tags[reader_id] = cg.static_buffer(config[CONF_ID], St25dvTag, 1)
        port = cg.new_Pvariable(config[CONF_NFC_PORT_ID], reader, tags[reader_id])
        cg.add(var.set_wired_port(port))
    if any(key in config for key in WIRED_KEYS):
        # A meter knows one FCB sequence per address (EN 13757-2:2018, 5.7.7), whichever instance sends
        source = config.get(CONF_PN5180_ID) or config[CONF_UART_ID]
        meter = (
            source.id,
            config.get(CONF_PRIMARY_ADDRESS),
            config.get(CONF_SECONDARY_ADDRESS),
        )
        fcbs = _get_data().wired_fcbs
        if meter not in fcbs:
            fcbs[meter] = cg.static_buffer(config[CONF_ID], MBusWiredFcb, 1)
        cg.add(var.set_wired_fcb(fcbs[meter]))
        if CONF_SECONDARY_ADDRESS in config:
            # Which meter is selected is shared by the instances of one source that select
            buses = _get_data().wired_buses
            if source.id not in buses:
                buses[source.id] = cg.static_buffer(config[CONF_ID], MBusWiredBus, 1)
            cg.add(var.set_wired_bus(buses[source.id]))
        cg.add_optional(var.set_max_datagrams, config.get(CONF_MAX_DATAGRAMS))
        cg.add_optional(var.set_primary_address, config.get(CONF_PRIMARY_ADDRESS))
        cg.add_optional(var.set_secondary_address, config.get(CONF_SECONDARY_ADDRESS))


SendNkeAction = mbus_ns.class_("SendNkeAction", automation.Action)
RequestUd2Action = mbus_ns.class_("RequestUd2Action", automation.Action)
SendUdAction = mbus_ns.class_("SendUdAction", automation.Action)


# A long frame carries up to 252 bytes behind the CI field (EN 13757-2:2018, 5.7)
MAX_DATA_LENGTH = 252


def _validate_datagram_action(config: ConfigType) -> ConfigType:
    if not config[CONF_WAIT_FOR_RESPONSE] and not config[CONF_CONTINUE_ON_ERROR]:
        raise cv.Invalid(
            f"'{CONF_CONTINUE_ON_ERROR}' cannot be false if '{CONF_WAIT_FOR_RESPONSE}' "
            "is false, because the automation does not wait for the result",
            path=[CONF_CONTINUE_ON_ERROR],
        )
    # Whether the instance can send is known once all of the configuration is read
    _get_data().action_targets.append(config[CONF_ID])
    return config


_DATAGRAM_ACTION_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.use_id(MBusComponent),
        cv.Optional(CONF_WAIT_FOR_RESPONSE, default=True): cv.boolean,
        cv.Optional(CONF_CONTINUE_ON_ERROR, default=True): cv.boolean,
        cv.Optional(CONF_ON_SUCCESS): cv.All(
            automation.validate_action_list,
            automation.validate_no_deferring_actions("mbus on_success", _HANDLER_DATA),
        ),
        cv.Optional(CONF_ON_ERROR): cv.All(
            automation.validate_action_list,
            automation.validate_no_deferring_actions("mbus on_error", _HANDLER_DATA),
        ),
    }
)

# Repeating SND_NKE or REQ_UD2 does no harm, so they get the two repetitions of EN 1434-3:2008, Annex D.2.1
_SEND_NKE_SCHEMA = _DATAGRAM_ACTION_SCHEMA.extend(
    {cv.Optional(CONF_MAX_RETRIES, default=2): cv.int_range(min=0, max=10)}
)
_SIMPLE_DATAGRAM_ACTION_SCHEMA = automation.maybe_simple_id(
    cv.All(_SEND_NKE_SCHEMA, _validate_datagram_action)
)

# parse_records: false hands the answer to on_success without reading it as records, for data a meter sends
# without marking it as manufacturer specific
_REQUEST_UD2_ACTION_SCHEMA = automation.maybe_simple_id(
    cv.All(
        _SEND_NKE_SCHEMA.extend(
            {cv.Optional(CONF_PARSE_RECORDS, default=True): cv.boolean}
        ),
        _validate_datagram_action,
    )
)

_SEND_UD_ACTION_SCHEMA = cv.All(
    _DATAGRAM_ACTION_SCHEMA.extend(
        {
            cv.Required(CONF_CI): cv.templatable(cv.hex_uint8_t),
            cv.Optional(CONF_DATA, default=[]): cv.templatable(
                cv.All(cv.ensure_list(cv.hex_uint8_t), cv.Length(max=MAX_DATA_LENGTH))
            ),
            cv.Optional(CONF_MAX_RETRIES, default=0): cv.int_range(min=0, max=10),
        }
    ),
    _validate_datagram_action,
)


@automation.register_action(
    "mbus.send_nke", SendNkeAction, _SIMPLE_DATAGRAM_ACTION_SCHEMA, synchronous=False
)
@automation.register_action(
    "mbus.request_ud2",
    RequestUd2Action,
    _REQUEST_UD2_ACTION_SCHEMA,
    synchronous=False,
)
async def datagram_action_to_code(
    config: ConfigType,
    action_id: ID,
    template_arg: cg.TemplateArguments,
    args: list[tuple],
) -> MockObj:
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    # Both default to true in C++ as well
    if not config[CONF_WAIT_FOR_RESPONSE]:
        cg.add(var.set_wait_for_response(False))
    if not config[CONF_CONTINUE_ON_ERROR]:
        cg.add(var.set_continue_on_error(False))
    if config[CONF_MAX_RETRIES]:
        cg.add(var.set_max_retries(config[CONF_MAX_RETRIES]))
    # Only mbus.request_ud2 has it, with true as the default in C++ as well
    if not config.get(CONF_PARSE_RECORDS, True):
        cg.add(var.set_parse_records(False))
    # A handler inside another handler sees its own variables; those of the outer one keep their place in the
    # argument list under another name
    names = {name for _, name in _HANDLER_ARGS}
    outer_args = []
    for type_, name in args:
        while name in names:
            name = f"outer_{name}"
        names.add(name)
        outer_args.append((type_, name))
    handler_template_arg = cg.TemplateArguments(
        *template_arg, *(type_ for type_, _ in _HANDLER_ARGS)
    )
    handler_args = [
        *outer_args,
        *_HANDLER_ARGS,
    ]
    for key, method in (
        (CONF_ON_SUCCESS, var.add_on_success),
        (CONF_ON_ERROR, var.add_on_error),
    ):
        if handlers := config.get(key):
            actions = await automation.build_action_list(
                handlers, handler_template_arg, handler_args
            )
            cg.add(method(actions))
    return var


@automation.register_action(
    "mbus.send_ud", SendUdAction, _SEND_UD_ACTION_SCHEMA, synchronous=False
)
async def send_ud_action_to_code(
    config: ConfigType,
    action_id: ID,
    template_arg: cg.TemplateArguments,
    args: list[tuple],
) -> MockObj:
    var = await datagram_action_to_code(config, action_id, template_arg, args)
    ci = await cg.templatable(config[CONF_CI], args, cg.uint8)
    cg.add(var.set_ci(ci))
    await automation.templatable_bytes(
        config[CONF_DATA],
        args,
        var.set_data_template,
        var.set_data_static,
        "mbus_send_ud_data",
    )
    return var
