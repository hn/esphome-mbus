#include "mbus.h"
#include "wireless_frame_codec.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cstdio>

#ifdef USE_MBUS_RADIO
// Wireless link layer: the frames of modes C and T in formats A and B, their CRCs and the filter for the meter.
// The "3 out of 6" decoding of mode T is here too, although EN 13757-4 has it with the modes and not in the link
// layer. The way from the meter is a radio. application.cpp handles CI dispatch, transport layer headers,
// decryption and records.
namespace esphome::mbus {

ESPHOME_LOG_TAG(TAG, "mbus");

// First block of the link layer: L, C, M (2 bytes) and A (6 bytes) (EN 13757-4:2019, Tables 27 and 30)
static constexpr size_t MBUS_DLL_HEADER_LENGTH = 10;

static constexpr size_t MBUS_RADIO_VALUES_SIZE = 48;

// The lines below are DEBUG ones; without that level nothing is formatted for them
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_DEBUG
// The signal values for a log line, with a leading blank: only what the radio reports
static void format_radio_values(const MBusReceiveMeta &meta, char *out) {
  size_t length = 0;
  out[0] = '\0';
  if (!std::isnan(meta.rssi)) {
    length += snprintf(out, MBUS_RADIO_VALUES_SIZE, " rssi=%.0f", meta.rssi);
  }
  if (!std::isnan(meta.lqi)) {
    snprintf(out + length, MBUS_RADIO_VALUES_SIZE - length, " lqi=%.0f freq_offset=%.0f", meta.lqi, meta.freq_offset);
  }
}

// One line per received frame; result is appended once the frame has passed its checks.
static void log_received(const LogString *frame_type, size_t received, size_t expected, uint8_t l_field,
                         const MBusReceiveMeta &meta, const LogString *result) {
  char radio[MBUS_RADIO_VALUES_SIZE];
  format_radio_values(meta, radio);
  ESP_LOGD(TAG, "Received %s: bytes=%u expected=%u L=%u%s%s", LOG_STR_ARG(frame_type), static_cast<unsigned>(received),
           static_cast<unsigned>(expected), l_field, radio, LOG_STR_ARG(result));
}
#else
static void log_received(const LogString *frame_type, size_t received, size_t expected, uint8_t l_field,
                         const MBusReceiveMeta &meta, const LogString *result) {}
#endif

void MBusComponent::parse_c_mode_(std::span<uint8_t> packet, const MBusReceiveMeta &meta) {
  if (packet.size() <= 12) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_DEBUG
    char radio[MBUS_RADIO_VALUES_SIZE];
    format_radio_values(meta, radio);
    ESP_LOGD(TAG, "Ignoring short mode C packet: bytes=%u%s", static_cast<unsigned>(packet.size()), radio);
#endif
    return;
  }

  MBusWirelessFrameFormat format = MBusWirelessFrameFormat::MBUS_WIRELESS_FRAME_FORMAT_UNKNOWN;
  if (packet[1] == wireless_frame_codec::FRAME_A_PREFIX) {
    format = MBusWirelessFrameFormat::MBUS_WIRELESS_FRAME_FORMAT_A;
  } else if (packet[1] == wireless_frame_codec::FRAME_B_PREFIX) {
    format = MBusWirelessFrameFormat::MBUS_WIRELESS_FRAME_FORMAT_B;
  } else {
    ESP_LOGD(TAG, "Ignoring mode C packet with unknown frame marker: marker=0x%02X bytes=%u", packet[1],
             static_cast<unsigned>(packet.size()));
    return;
  }

  uint8_t *frame = packet.data() + 2;
  const uint8_t l_field = frame[0];
  const size_t body_length = format == MBusWirelessFrameFormat::MBUS_WIRELESS_FRAME_FORMAT_A
                                 ? wireless_frame_codec::packet_len_frame_a(l_field)
                                 : wireless_frame_codec::packet_len_frame_b(l_field);
  // 0 says that no frame has this L field
  const size_t expected = body_length == 0 ? 0 : body_length + 2;
  const bool format_a = format == MBusWirelessFrameFormat::MBUS_WIRELESS_FRAME_FORMAT_A;
  const LogString *format_name = format_a ? LOG_STR("A") : LOG_STR("B");
  const LogString *frame_type = format_a ? LOG_STR("mode C format A frame") : LOG_STR("mode C format B frame");

  if (expected == 0 || packet.size() < expected) {
    log_received(frame_type, packet.size(), expected, l_field, meta, LOG_STR(""));
    ESP_LOGD(TAG, "Length mismatch for mode C format %s frame: received=%u expected=%u L=%u", LOG_STR_ARG(format_name),
             static_cast<unsigned>(packet.size()), static_cast<unsigned>(expected), l_field);
    return;
  }

  // Some transports (e.g. fixed-length SX126x reception) always deliver a fixed-size buffer padded
  // with trailing noise after the real frame; only the part accounted for by the L field is real.
  const size_t frame_length = expected - 2;

  uint8_t failed_block = 0;
  size_t stripped_length = 0;
  const bool crc_ok =
      format == MBusWirelessFrameFormat::MBUS_WIRELESS_FRAME_FORMAT_A
          ? wireless_frame_codec::strip_frame_a_crcs(frame, frame_length, frame, &stripped_length, &failed_block)
          : wireless_frame_codec::strip_frame_b_crcs(frame, frame_length, frame, &stripped_length, &failed_block);
  if (!crc_ok) {
    log_received(frame_type, packet.size(), expected, l_field, meta, LOG_STR(""));
    ESP_LOGD(TAG, "CRC failed: mode=C/%s block=%u", LOG_STR_ARG(format_name), failed_block);
    return;
  }

  if (!this->wireless_frame_wanted_({frame, stripped_length})) {
    return;
  }
  log_received(frame_type, packet.size(), expected, l_field, meta, LOG_STR(", CRC ok"));
  this->handle_wireless_link_frame_({frame, stripped_length}, meta);
}

void MBusComponent::parse_t_mode_(std::span<uint8_t> packet, const MBusReceiveMeta &meta) {
  uint8_t l_field = 0;
  if (!wireless_frame_codec::decode_3of6_first_byte(packet.data(), packet.size(), &l_field)) {
    ESP_LOGD(TAG, "Ignoring non-mode-C packet with invalid mode T 3-of-6 prefix: bytes=%u first=0x%02X",
             static_cast<unsigned>(packet.size()), packet[0]);
    return;
  }

  const size_t expected_decoded = wireless_frame_codec::packet_len_frame_a(l_field);
  const size_t expected_encoded = wireless_frame_codec::encoded_size_3of6(expected_decoded);
  const LogString *frame_type = LOG_STR("mode T frame");
  if (expected_decoded == 0 || packet.size() < expected_encoded) {
    log_received(frame_type, packet.size(), expected_encoded, l_field, meta, LOG_STR(""));
    ESP_LOGD(TAG, "Length mismatch for mode T frame: received=%u expected=%u L=%u",
             static_cast<unsigned>(packet.size()), static_cast<unsigned>(expected_encoded), l_field);
    return;
  }

  // As in parse_c_mode_(): decode only the L-field-accounted-for portion, ignoring any trailing
  // padding a fixed-length transport may have delivered.
  uint8_t *frame = packet.data();
  size_t decoded_length = 0;
  if (!wireless_frame_codec::decode_3of6(frame, expected_encoded, frame, &decoded_length) ||
      decoded_length != expected_decoded) {
    log_received(frame_type, packet.size(), expected_encoded, l_field, meta, LOG_STR(""));
    ESP_LOGD(TAG, "3-of-6 decoding failed: mode=T");
    return;
  }

  uint8_t failed_block = 0;
  size_t stripped_length = 0;
  if (!wireless_frame_codec::strip_frame_a_crcs(frame, decoded_length, frame, &stripped_length, &failed_block)) {
    log_received(frame_type, packet.size(), expected_encoded, l_field, meta, LOG_STR(""));
    ESP_LOGD(TAG, "CRC failed: mode=T block=%u", failed_block);
    return;
  }

  if (!this->wireless_frame_wanted_({frame, stripped_length})) {
    return;
  }
  log_received(frame_type, packet.size(), expected_encoded, l_field, meta, LOG_STR(", CRC ok"));
  this->handle_wireless_link_frame_({frame, stripped_length}, meta);
}

// C fields a meter sends by itself (EN 13757-4:2019, Table 34), with the leading blank of the log line
static const LogString *control_name(uint8_t control) {
  switch (control) {
    case 0x44:
      return LOG_STR(" (SND-NR)");
    case 0x46:
      return LOG_STR(" (SND-IR)");
    case 0x47:
      return LOG_STR(" (ACC-NR)");
    case 0x48:
      return LOG_STR(" (ACC-DMD)");
    default:
      return LOG_STR("");
  }
}

// The filter for meter_id, in front of every DEBUG line about a valid frame: those of other meters are many.
// The frame has a CI field behind the first block: the length calculation accepts no L field without one.
bool MBusComponent::wireless_frame_wanted_(std::span<const uint8_t> frame) const {
  // The configured meter may also be named by a long header
  if (this->meter_id_ == 0 || wireless_frame_codec::has_meter_id(frame.data(), frame.size(), this->meter_id_)) {
    return true;
  }
  ESP_LOGV(TAG, "Ignoring frame of meter ID 0x%08X, configured meter ID is 0x%08X",
           static_cast<unsigned>(encode_uint32(frame[7], frame[6], frame[5], frame[4])),
           static_cast<unsigned>(this->meter_id_));
  return false;
}

void MBusComponent::handle_wireless_link_frame_(std::span<const uint8_t> frame, const MBusReceiveMeta &meta) {
  const uint16_t manufacturer = encode_uint16(frame[3], frame[2]);
  char manufacturer_str[4]{};
  manufacturer_to_str(manufacturer, manufacturer_str);
  const uint32_t meter_id = encode_uint32(frame[7], frame[6], frame[5], frame[4]);

  ESP_LOGD(TAG, "Wireless link: C=0x%02X%s M=%s ID=0x%08X Version=0x%02X DevType=0x%02X", frame[1],
           LOG_STR_ARG(control_name(frame[1])), manufacturer_str, static_cast<unsigned>(meter_id), frame[8], frame[9]);

  const uint8_t *app = frame.data() + MBUS_DLL_HEADER_LENGTH;
  MBusUserData user_data;
  user_data.ci = app[0];
  user_data.data = app + 1;
  user_data.length = frame.size() - MBUS_DLL_HEADER_LENGTH - 1;
  user_data.has_meter_address = true;
  user_data.wireless = true;
  for (size_t i = 0; i < user_data.meter_address.size(); i++) {
    user_data.meter_address[i] = frame[2 + i];
  }
  MBusApplicationResult result;
  this->handle_user_data_(user_data, &result);
  this->report_received_(result.result, result.ci, frame, result.data, meta);
}

}  // namespace esphome::mbus
#endif  // USE_MBUS_RADIO
