# esphome-mbus

A generic, transport-independent M-Bus / wM-Bus [external component](https://esphome.io/components/external_components/)
for [ESPHome](https://esphome.io/): wireless (CC1101, SX126x, SX127x), wired (UART, infrared) and NFC
(PN5180 reader, ST25DV tag in the meter) M-Bus in one component core, with a full DIF/VIF/VIFE record dump
instead of built-in per-meter drivers.

> [!NOTE]
> **Project Status:** Still early, but settling. Most of it works and is tested on real hardware, yet much
> of the groundwork is still in motion. This repository aims to stay compatible with the latest ESPHome
> release, while internal development versions are usually a step ahead. Please share ideas as an issue
> first rather than as a pull request — the code may already have moved on.

> [!TIP]
> **Help wanted:** I only have a few meters to test with. If you try this with your M-Bus hardware, please
> open an issue and tell me how it went — whether it worked or not.

Please do me a favor: :thumbsup: If you use any information or code you find here, please link back to this page.
:star: Also, please consider to star this project. I really like to keep track of who is using this to do creative things, especially if you are from other parts of the world.
:smiley: You are welcome to open an issue to report on your personal success project and share it with others.

## Design Philosophy

Other (w)M-Bus options exist for ESPHome; this one is built around a few specific choices:

- **Reuses existing ESPHome hardware components.** Wireless (CC1101, SX126x, SX127x) and wired (UART, via
  an external transceiver) all go through ESPHome's own radio/UART components — no custom hardware
  drivers to maintain. The one exception is the PN5180 NFC reader, which ESPHome has no component for:
  its driver `pn5180` comes with this repository.
- **One component, every transport.** Wireless and wired share the same core: link framing → application
  layer → DIF/VIF/VIFE records → ESPHome entities. Wired M-Bus runs over any ESPHome UART, including
  `tcp_uart` for a meter behind a serial-to-TCP converter.
- **No built-in meter drivers.** Instead of a maintained per-model driver database, `esphome-mbus` decodes
  and dumps the full DIF/VIF/VIFE record structure — raw value, decoded value, unit, storage/tariff/
  subunit, function — so you can see exactly what your meter sends and build `sensor:`/`binary_sensor:`/
  `text_sensor:` entities for it directly in YAML, without waiting for someone to add your specific meter
  to a driver list.
- **No external libraries.** Framing and record decoding are plain ESPHome C++ that follows ESPHome's own
  rules (no heap allocation per datagram), and decryption uses the AES implementation the
  framework already ships — nothing extra to vendor or version-pin beyond ESPHome itself.
- **Transparent scaling.** Published sensor values are unscaled; you apply scaling via ESPHome's own
  `filters:`, so nothing is hidden inside a driver.

## Architecture

```
wireless (CC1101 / SX126x / SX127x)          ---  wireless link  --\
wired UART (two-wire / infrared / tcp_uart)  --\                    >--  application layer  -->  records  -->  entities
NFC (PN5180 + ST25DV tag in the meter)       --/  wired link  -----/
```

The `mbus` component picks exactly one source per instance (`cc1101_id`, `sx126x_id`, `sx127x_id`,
`uart_id`, or `pn5180_id`); multiple `mbus:` instances are supported (e.g. several meters on one link).
See [`components/mbus`](components/mbus) for the implementation.

## Configuration Example

A meter needs only three short blocks: a radio that receives, `mbus` that decodes, and one `sensor:` entry
per value you want.

```yaml
external_components:
  - source: github://hn/esphome-mbus@main
    components: [mbus]

spi:
  clk_pin: GPIOXX
  mosi_pin: GPIOXX
  miso_pin: GPIOXX

cc1101:
  id: cc1101_radio
  cs_pin: GPIOXX
  gdo0_pin: GPIOXX
  packet_mode: true
  packet_length: !lambda return esphome::mbus::wireless_frame_codec::expected_packet_length(x);
  frequency: 868.95MHz
  # ... see the cc1101 example for the remaining radio settings

mbus:
  - id: water_meter
    cc1101_id: cc1101_radio
    meter_id: 0x12345678  # the meter's identification number; needed for entities and decryption
    dump_records: true
    # decryption_key: !secret meter_aes_key  # for encrypted (mode 5 or mode 7) meters
    # compact_frames: true  # optional: read compact frames

# The M-Bus YAML Builder creates these entries from your meter's log,
# see "Building a YAML for Your Meter" below
sensor:
  - platform: mbus
    mbus_id: water_meter
    name: "Total water consumption"
    dif: 0x04
    vif: 0x13
    unit_of_measurement: "m³"
    device_class: water
    state_class: total_increasing
    accuracy_decimals: 3
    filters:
      - multiply: 0.001
```

Instead of `cc1101_id`, you can use `sx126x_id` or `sx127x_id` with a configured `sx126x`/`sx127x` radio
component.

A radio hears every meter in range. `meter_id` limits an instance to one meter; it is required as soon as
the instance has entities or a `decryption_key`, so that one meter's values never end up on another's
entities. Without it, an instance can still dump the records of every meter in range, which is the way to
find the number of your meter.

### Wired M-Bus Example

Wired M-Bus over UART works the same way, just with a different source and no radio-specific settings.
The meter is addressed either by `secondary_address` or by `primary_address` (`0`-`250`, or `254` if it
is the only meter on the bus); `update_interval` controls how often it's polled (defaults to `60s`). If
the meter announces more datagrams, up to `max_datagrams` of them are read per readout (defaults to `8`).
The UART has to be set to 8 data bits, even parity and 1 stop bit:

```yaml
uart:
  - id: mbus_uart
    tx_pin: GPIOXX
    rx_pin: GPIOXX
    baud_rate: 2400
    parity: EVEN

mbus:
  - id: heat_meter
    uart_id: mbus_uart
    secondary_address: 0x1234567812345678
    update_interval: 60s
    dump_records: true
```

Wired M-Bus needs an external M-Bus master transceiver between the UART pins and the physical
two-wire bus — it supplies the bus's 24-36V power and converts between the bus's current-loop modulation
and standard UART logic levels. This component only speaks the resulting byte stream on top of that; it
doesn't provide or replace the transceiver itself.

### Infrared M-Bus Example

Many meters also speak M-Bus over their optical interface. That is the wired protocol over an infrared
LED and a photodiode on the UART pins (again 8 data bits, even parity, 1 stop bit), plus a wake-up before
the first datagram:

```yaml
mbus:
  - id: water_meter
    uart_id: ir_uart
    primary_address: 254
    # Optical readouts cost the meter battery, and some meters limit them per day
    update_interval: 24h
    # The optical interface sleeps to save battery: after this long without traffic, the next request
    # starts with a wake-up sequence (2.2 s of 0x55). Needs ESP32 or ESP8266.
    wakeup_after_idle: 10s
    dump_records: true
```

Entries under `sensor:`/`binary_sensor:`/`text_sensor:` work as with any other source. To read the meter on
demand instead, set `update_interval: never` and use the `mbus.request_ud2` action:

```yaml
button:
  - platform: template
    name: "Read meter"
    on_press:
      - mbus.request_ud2: water_meter
```

### TCP M-Bus Example

A meter behind a serial-to-TCP converter is read through ESPHome's `tcp_uart`, which takes the place of
the UART:

```yaml
tcp_uart:
  - id: mbus_tcp
    host: 192.168.0.42
    port: 10001
    baud_rate: 2400  # bus speed behind the converter, sets the timeouts

mbus:
  - id: heat_meter
    uart_id: mbus_tcp
    primary_address: 1
```

### NFC M-Bus Example

Some meters contain an ST25DV NFC tag and answer wired M-Bus datagrams through its mailbox. An NXP PN5180
reader with its antenna on the meter reads them; this repository brings the reader component as `pn5180`
(driver) and `pn5180_spi` (on an SPI bus), and the instance uses it as its source:

```yaml
external_components:
  - source: github://hn/esphome-mbus@main
    components: [mbus, pn5180, pn5180_spi]

pn5180_spi:
  id: nfc_reader
  cs_pin: GPIOXX
  busy_pin: GPIOXX
  reset_pin: GPIOXX
  irq_pin: GPIOXX  # optional
  update_interval: never

mbus:
  - id: water_meter
    pn5180_id: nfc_reader
    # Every readout wakes the meter and costs its battery
    update_interval: 1h
    dump_records: true
```

Every access to the tag wakes the meter, so nothing talks to it on its own: the reader needs
`update_interval: never`, and the instance needs an `update_interval` (`never` for readouts by
`mbus.request_ud2` only). Without an address the instance uses `primary_address: 254`, which the meter behind
the tag answers. The PN5180 module needs both supplies, 5 V and 3.3 V: without 5 V it answers on SPI, but the
RF field stays off.

### Automations

The `on_receive` trigger of an `mbus:` instance fires for every valid datagram the instance accepts, after
the entities have been updated: with a `meter_id`, or on a wired link, only those of its meter, otherwise
those of every meter in range.

```yaml
mbus:
  - id: water_meter
    cc1101_id: cc1101_radio
    on_receive:
      - lambda: |-
          ESP_LOGI("main", "%s, CI=0x%02X, %u bytes, rssi=%.0f", LOG_STR_ARG(mbus::mbus_result_to_str(result)),
                   ci, (unsigned) x.size(), rssi);
```

The wired actions `mbus.send_nke`, `mbus.request_ud2` and `mbus.send_ud` take `on_success` and `on_error`,
and `max_retries` (default `2`, for `mbus.send_ud` `0`). With `parse_records: false`, `mbus.request_ud2`
decrypts the answer without reading it as records.

```yaml
button:
  - platform: template
    name: "Read meter"
    on_press:
      - mbus.request_ud2:
          id: water_meter
          on_success:
            - logger.log: "Meter read"
          on_error:
            - lambda: |-
                ESP_LOGW("main", "Readout failed: %s", LOG_STR_ARG(mbus::mbus_result_to_str(result)));
```

### Complete Examples

The repository has full, ready-to-flash configurations: three for the same wireless meter (WaterStarM M-ETH
Q3 2.5), one per radio chip, one for a wired meter and one for a meter read by NFC. Besides the source and
`mbus:` config, each includes working `sensor:` entities, so any of them doubles as a complete reference for
wiring everything else in this README together into a real device.

- [`watermeter-waterstarm-cc1101.yaml`](watermeter-waterstarm-cc1101.yaml) — bare CC1101 breakout board.
- [`watermeter-waterstarm-sx126x.yaml`](watermeter-waterstarm-sx126x.yaml) — Heltec WiFi LoRa 32 board
  (not a bare breakout). Limited to 255 bytes on the air interface, see
  [Known Limitations](#known-limitations--roadmap).
- [`watermeter-waterstarm-sx127x.yaml`](watermeter-waterstarm-sx127x.yaml) — bare SX1276 breakout board.
- [`watermeter-wfc21-wired.yaml`](watermeter-wfc21-wired.yaml) — Siemens/Qundis WFC21 water meter on the
  two-wire bus, ESP8266 with an M-Bus master board.
- [`watermeter-qalcosonic-nfc.yaml`](watermeter-qalcosonic-nfc.yaml) — Axioma Qalcosonic W1 water meter by
  NFC, ESP8266 with a PN5180 module.

## Building a YAML for Your Meter

There's no driver database to look your meter up in. Instead, `mbus` can log every record your meter
sends — the record dump — and the [M-Bus YAML Builder](https://html-preview.github.io/?url=https://github.com/hn/esphome-mbus/blob/main/mbus-yaml-builder.html)
turns that log into ready-made entries:

1. **Set `dump_records: true`** and flash. Every record your meter sends gets logged as one `Record:`
   line at `DEBUG` level.
2. **Paste the log into the [M-Bus YAML Builder](https://html-preview.github.io/?url=https://github.com/hn/esphome-mbus/blob/main/mbus-yaml-builder.html)**,
   tick the values you want and copy the `sensor:`/`binary_sensor:`/`text_sensor:` entries it suggests. The
   page is a single file that runs in your browser; nothing is uploaded. Alternatively, write the entries
   by hand from the fields of the `Record:` lines, as shown below.
3. **Set `dump_records: false`** again once your entities are in place. Formatting and logging every
   record on every received datagram costs CPU on top of the actual decoding; only turn it back on
   temporarily when you're adding a new entity or debugging.

### Example dump output

Each `Record:` line shows everything needed to match it: `dif`, `vif` (and `vif_ext` if the VIF uses an
extension), `storage`/`tariff`/`subunit`, `function`, `vife`, plus the raw bytes and the decoded value/unit
for context. Illustrative example, in the shape the real log lines take, for a WaterStarM water meter
(manufacturer `DWZ`):

```text
[D][mbus:034]: Received mode C format A frame: bytes=219 expected=219 L=190 rssi=-67 lqi=0 freq_offset=-3174, CRC ok
[D][mbus:191]: Wireless link: C=0x44 (SND-NR) M=DWZ ID=0x12345678 Version=0x02 DevType=0x07
[D][mbus:497]: Layers: ELL CI=0x8C, AFL FCL=0x2C00 AuthType=5 Counter=543 MacBytes=8
[D][mbus:237]: Header: CI=0x7A AccessNr=43 Status=0x00 Config=0x0790 Mode=7 EncryptedBytes=144
[D][mbus:328]: Security: mode 7, MAC ok, decryption ok
[D][mbus:118]: Record: dif=0x04 vif=0x13 storage=0 tariff=0 subunit=0 function=instantaneous pos=8 vif_raw=0x13 dife=[] vife=[] data_type=int32 raw=A7.BF.01.00 raw_value=114599; decoded: scale=0.001 unit=m3 value=114.599
[D][mbus:118]: Record: dif=0x44 vif=0x13 storage=1 tariff=0 subunit=0 function=instantaneous pos=14 vif_raw=0x93 dife=[] vife=[0x3C] data_type=int32 raw=0C.00.00.00 flags=backward_flow raw_value=12; decoded: scale=0.001 unit=m3 value=0.012
[D][mbus:118]: Record: dif=0x04 vif=0x6D storage=0 tariff=0 subunit=0 function=instantaneous pos=21 vif_raw=0x6D dife=[] vife=[] data_type=datetime_type_f raw=1E.0E.0F.33; decoded: value=2024-03-15T14:30
[D][mbus:118]: Record: dif=0x02 vif=0x7D storage=0 tariff=0 subunit=0 function=instantaneous pos=27 vif_raw=0xFD vif_ext=0x7D17 dife=[] vife=[] data_type=int16 raw=50.00 raw_value=80; decoded: scale=1 unit=flags value=80
```

The first record line, for example, turns directly into:

```yaml
sensor:
  - platform: mbus
    mbus_id: water_meter
    name: "Total water consumption"
    dif: 0x04
    vif: 0x13
    unit_of_measurement: "m³"
    device_class: water
    state_class: total_increasing
    accuracy_decimals: 3
    filters:
      - multiply: 0.001  # matches "decoded: scale=0.001" from the dump
```

The fourth record line, with its `vif_ext=0x7D17` flags/status word, turns into a `binary_sensor:` picking out
one bit — `raw_value=80` is `0b01010000`, so bit 4 is set:

```yaml
binary_sensor:
  - platform: mbus
    mbus_id: water_meter
    name: "Meter battery"
    dif: 0x02
    vif: 0x7D
    vif_ext: 0x7D17
    bit: 4
    device_class: battery
```

### Matching rules

- An entry matches a record exactly: `dif`, `vif`, `vif_ext`, `storage`, `tariff`, `subunit` and `vife` are
  always compared. A field you leave unset has its default: no `vif_ext`, `tariff` and `subunit` 0, no VIFEs,
  and for `storage` the bit the `dif` carries. A VIFE changes what a value means (a WaterStarM sends the
  volume and the backward flow with the same `dif`/`vif`, the latter with `vife: [0x3C]`), so an entry
  without `vife` never matches a record with one.
- `vif` and `vif_ext` are written as the `Record:` line shows them: `vif` without its extension bit,
  `vif_ext` starting with the `vif`. Other values are rejected when the configuration is validated.
- The `function` (`instantaneous`, `maximum`, `minimum`, `value_during_error`) and the lowest bit of `storage`
  are already part of the `dif`, so neither is ever needed to tell two records apart. You may still set
  them; a value that contradicts the `dif` is rejected when the configuration is validated.
- Every configured `sensor:`/`binary_sensor:`/`text_sensor:` entry that matches a record gets it; you can
  have more than one entity match the same record if that's useful.
- For `binary_sensor:`, `bit` selects which bit of the record's raw integer value to expose; it isn't part
  of the record matching itself, just which bit of an already-matched record to publish.

### Encryption

Most wireless meters encrypt their data. Set `decryption_key` to the meter's AES key as 32 hex characters;
it is individual to each meter and usually supplied by the manufacturer, or by the utility that owns the
meter. On a radio, `decryption_key` needs `meter_id`. The security mode (5 or 7) is taken from the datagram
itself, so there is nothing else to set. Without the key, or with a wrong one, the log says so and no values are published.

With a `decryption_key`, a datagram is only read if it is encrypted, or in mode 7 at least authenticated,
with that key; unprotected data from the same meter is ignored. The one exception is an application error
(CI `6Eh`, `6Fh`, `70h`): it is accepted unencrypted and reported as `application error`. This follows the
M-Bus standard (EN 13757-7), which has the meter answer in plain text after a security error. Such a
datagram carries no meter values. Without a `decryption_key`, no AES code is built into the firmware.

### Compact frames

Some meters (Kamstrup and others) send most of their data as compact frames: the record headers come once in
a full frame, and the following datagrams carry the values only. Setting `compact_frames: true` reads them
once a full frame has been seen. On a radio this needs `meter_id`, because the learned format belongs to one
meter.

## Supported Transports & Validation Status

### Wireless (CC1101, SX126x, SX127x)

All three radios go through the same transport-independent wM-Bus framing/decoding, so what's
implemented doesn't vary by chip:

| wM-Bus mode/format | Validated against real hardware |
|---|---|
| C1 Format A | Yes — WaterStarM water meter, on all three radios |
| C1 Format B | No — host-side test vectors only |
| T1 | Yes — WaterStarM water meter, on SX127x |

### Security and Application Layer

Decryption and the application layer are the same for every transport:

| Feature | Validated against real hardware |
|---|---|
| Security mode 5 (AES-128 CBC), short header | Yes — WaterStarM water meter, on all three radios |
| Security mode 7 (AES-128 CBC with key derivation, authenticated by the AFL) | Yes — WaterStarM water meter (OMS 4), on all three radios |
| Security modes 5 and 7 behind a long header, partial encryption | No — host-side test vectors only |
| Encrypted Extended Link Layer (AES-128 counter mode) | No — host-side test vectors only |
| Compact frames (`compact_frames: true`) | No — host-side test vectors only |

### Wired / Other

| Transport | Validated against real hardware |
|---|---|
| Wired M-Bus over UART, optical (infrared) interface | Yes — WaterStarM water meter, primary address |
| Wired M-Bus over UART, two-wire bus with a transceiver | Yes — Siemens WFC21 water meter |
| Addressing by `secondary_address` | Yes — Siemens WFC21 water meter, complete and with wildcards |
| Several meters on one bus, readouts of several datagrams | No — simulated meter only |
| Wired M-Bus over TCP (ESPHome's `tcp_uart`) | No — simulated meter only |
| NFC (PN5180 reader, ST25DV tag) | Partly — an ST25DV tag with a replayed meter, not yet a real meter |

### Platforms

The component builds for ESP32, ESP8266 and RP2040 and has run on real hardware on all three.

## Radio component history

`mbus` needs long packet receive (packets longer than the radio's FIFO, with a length known only from the
first bytes) from `cc1101` and `sx127x`. Earlier versions of this repository shipped patched copies of both
components for it; the changes were merged into ESPHome
([esphome/esphome#17578](https://github.com/esphome/esphome/pull/17578),
[#18547](https://github.com/esphome/esphome/pull/18547),
[#22300](https://github.com/esphome/esphome/pull/22300)) and are part of ESPHome 2026.12, which is the
minimum version now.

## Known Limitations / Roadmap

- CC1101 and SX127x: ESPHome reads the radio's receive buffer from its cooperative main loop, so a
  component that blocks the loop for too long can cost a datagram. Keep slow components off the receiver.
  This is a property of ESPHome's radio components, not of `mbus`.
- Wired M-Bus decodes the variable data structure only; the fixed data structure isn't supported, and
  there is no search for unknown meters on the bus.
- Not implemented: a fragmented AFL, compact frames with partial encryption, format frames and alarm
  datagrams.
- SX126x is hardware-capped at 255 bytes on the air interface — enough for most C1 datagrams, but not
  necessarily for longer ones or T1 (3-of-6 encoding inflates the on-air size). This is a hardware limit,
  not a missing patch — there's no workaround.

## License

Same as upstream ESPHome: the [ESPHome License](https://github.com/esphome/esphome/blob/dev/LICENSE)
(MIT and GPL, split by part of the codebase).
