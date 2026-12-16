#include "mbus.h"
#include "records_codec.h"
#include "vif_table.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

#include <algorithm>
#include <cinttypes>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace esphome::mbus {

ESPHOME_LOG_TAG(TAG, "mbus");

static constexpr StringRef MBUS_INVALID_TEXT = StringRef::from_lit("invalid");

static MBusRecordFunction dif_function_from_dif(uint8_t dif) {
  switch ((dif >> 4) & 0x03) {
    case 0:
      return MBusRecordFunction::MBUS_RECORD_FUNCTION_INSTANTANEOUS;
    case 1:
      return MBusRecordFunction::MBUS_RECORD_FUNCTION_MAXIMUM;
    case 2:
      return MBusRecordFunction::MBUS_RECORD_FUNCTION_MINIMUM;
    case 3:
      return MBusRecordFunction::MBUS_RECORD_FUNCTION_VALUE_DURING_ERROR;
    default:
      return MBusRecordFunction::MBUS_RECORD_FUNCTION_INSTANTANEOUS;
  }
}

// Appends printf-style text to a fixed buffer; output beyond the buffer is cut off.
static void append_to(char *buffer, size_t size, size_t &length, const char *format, ...) {
  if (length + 1 >= size) {
    return;
  }
  va_list args;
  va_start(args, format);
  const int written = vsnprintf(buffer + length, size - length, format, args);
  va_end(args);
  if (written > 0) {
    length = std::min(size - 1, length + static_cast<size_t>(written));
  }
}

static void append_hex_list(char *buffer, size_t size, size_t &length, const char *name, const uint8_t *data,
                            size_t count) {
  append_to(buffer, size, length, " %s=[", name);
  for (size_t i = 0; i < count; i++) {
    append_to(buffer, size, length, i == 0 ? "0x%02X" : ",0x%02X", data[i]);
  }
  append_to(buffer, size, length, "]");
}

// In the order of records_codec::HeaderResult
PROGMEM_STRING_TABLE(HeaderResults, "ok", "truncated DIFE", "too many DIFE entries", "missing VIF",
                     "missing custom VIF length", "custom VIF too long", "truncated custom VIF", "truncated VIFE",
                     "too many VIFE entries", "unknown");

static const LogString *header_result_to_str(records_codec::HeaderResult result) {
  return HeaderResults::get_log_str(static_cast<uint8_t>(result), HeaderResults::LAST_INDEX);
}

// A whole number as it was sent and as the value of the record
static void set_integer(MBusRecord &record, int64_t value) {
  record.raw_value = value;
  record.has_raw_value = true;
  record.value = static_cast<double>(value);
  record.has_value = true;
}

#ifdef USE_MBUS_DUMP_RECORDS
static void log_record(const MBusRecord &record) {
  char message[512];
  size_t length = 0;
  append_to(message, sizeof(message), length,
            "Record: dif=0x%02X vif=0x%02X storage=%" PRIu64 " tariff=%u subunit=%u function=%s pos=%u vif_raw=0x%02X",
            record.dif, record.vif, static_cast<uint64_t>(record.storage), static_cast<unsigned>(record.tariff),
            static_cast<unsigned>(record.subunit), LOG_STR_ARG(mbus_record_function_to_str(record.function)),
            static_cast<unsigned>(record.pos), record.vif_raw);
  if (record.has_vif_ext) {
    append_to(message, sizeof(message), length, " vif_ext=0x%04X", static_cast<unsigned>(record.vif_ext));
  }
  append_hex_list(message, sizeof(message), length, "dife", record.dife.data(), record.dife.size());
  append_hex_list(message, sizeof(message), length, "vife", record.vife.data(), record.vife.size());
  char raw[format_hex_pretty_size(MBUS_MAX_LOG_BYTES)];
  format_hex_pretty_to(raw, record.raw_data, std::min(record.raw_length, MBUS_MAX_LOG_BYTES), '.');
  append_to(message, sizeof(message), length, " data_type=%s raw=%s", LOG_STR_ARG(record.data_type), raw);
  if (!record.custom_vif.empty()) {
    // Sent with its last character first; goes straight into the line, up to a zero byte
    append_to(message, sizeof(message), length, " custom_vif=");
    for (size_t i = record.custom_vif.size(); i > 0 && length + 1 < sizeof(message); i--) {
      if (record.custom_vif[i - 1] == 0x00) {
        break;
      }
      message[length++] = static_cast<char>(record.custom_vif[i - 1]);
    }
    message[length] = '\0';
  }
  // The names of the VIFEs go straight into the line; without one the label is taken back
  // Behind a manufacturer specific VIF the VIFEs have no names
  static constexpr char FLAGS_LABEL[] = " flags=";
  const size_t flags_start = length + sizeof(FLAGS_LABEL) - 1;
  VifeEffects vife_effects;
  if (record.vif != 0x7F && flags_start + 1 < sizeof(message)) {
    vife_effects =
        vife_interpret(record.vife.data(), record.vife.size(), message + flags_start, sizeof(message) - flags_start);
    if (message[flags_start] != '\0') {
      std::memcpy(message + length, FLAGS_LABEL, sizeof(FLAGS_LABEL) - 1);
      length = flags_start + std::strlen(message + flags_start);
    } else {
      message[length] = '\0';
    }
  }
  if (!record.decoded.empty()) {
    append_to(message, sizeof(message), length, "; decoded: value=%s", record.decoded.c_str());
  } else {
    if (record.has_raw_value) {
      append_to(message, sizeof(message), length, " raw_value=%" PRId64, static_cast<int64_t>(record.raw_value));
    }
    // Scale and unit of the VIF are diagnostic only: sensors publish the unscaled value, so the filters of
    // ESPHome stay in control
    double scale = 1.0;
    const LogString *unit = nullptr;
    if (vif_scale_unit(record.vif_ext, &scale, &unit) && record.has_value) {
      append_to(message, sizeof(message), length, "; decoded: scale=%.12g unit=%s value=%.12g", scale,
                LOG_STR_ARG(unit), record.value * scale * vife_effects.factor);
    }
  }
  ESP_LOGD(TAG, "%s", message);
}

static void log_special_record(uint8_t dif, size_t pos, const LogString *data_type, const uint8_t *data,
                               size_t length) {
  char raw[format_hex_pretty_size(MBUS_MAX_LOG_BYTES)];
  format_hex_pretty_to(raw, data, std::min(length, MBUS_MAX_LOG_BYTES), '.');
  ESP_LOGD(TAG, "Record: dif=0x%02X pos=%u data_type=%s raw=%s; decoded: type=%s", dif, static_cast<unsigned>(pos),
           LOG_STR_ARG(data_type), raw, LOG_STR_ARG(data_type));
}
#endif  // USE_MBUS_DUMP_RECORDS

template<typename F> bool MBusComponent::parse_records_(std::span<const uint8_t> payload, F &&callback) {
  size_t pos = 0;
  // Text of the record in progress, which MBusRecord::decoded points to
  char decoded[std::max(records_codec::MAX_ASCII_LENGTH + 1, MBUS_DATE_TIME_TEXT_SIZE)];
  while (pos < payload.size()) {
    // Special DIFs: 2Fh idle filler, 0Fh manufacturer specific data, 1Fh the same with more records in the next
    // datagram (EN 13757-3:2018, Table 6)
    while (pos < payload.size() && payload[pos] == 0x2F) {
      pos++;
    }
    if (pos >= payload.size()) {
      return true;
    }

    const size_t record_pos = pos;
    const uint8_t dif = payload[pos++];
    if (dif == 0x0F) {
#ifdef USE_MBUS_DUMP_RECORDS
      if (this->dump_records_enabled_) {
        log_special_record(dif, record_pos, LOG_STR("manufacturer_specific"), payload.data() + pos,
                           payload.size() - pos);
      }
#endif
      return true;
    }
    if (dif == 0x1F) {
#ifdef USE_MBUS_WIRED
      this->more_records_follow_ = true;
#endif
#ifdef USE_MBUS_DUMP_RECORDS
      if (this->dump_records_enabled_) {
        log_special_record(dif, record_pos, LOG_STR("more_records_follow"), payload.data() + pos, payload.size() - pos);
      }
#endif
      return true;
    }
    // The other special functions are reserved or a request sent to the meter: no record follows a known layout
    if ((dif & 0x0F) == 0x0F) {
      ESP_LOGW(TAG, "Record parse stopped: pos=%u reason=special function dif=0x%02X",
               static_cast<unsigned>(record_pos), dif);
      return false;
    }

    records_codec::RecordHeader header;
    const records_codec::HeaderResult header_result =
        records_codec::parse_record_header(payload.data() + record_pos, payload.size() - record_pos, &header);
    if (header_result != records_codec::HeaderResult::HEADER_RESULT_OK) {
      ESP_LOGW(TAG, "Record parse stopped: pos=%u reason=%s dif=0x%02X", static_cast<unsigned>(record_pos),
               LOG_STR_ARG(header_result_to_str(header_result)), dif);
      return false;
    }
    // Up to 10 DIFEs give 41 bits of storage number, 20 of tariff and 10 of subunit (EN 13757-3:2018, 6.3.5)
    uint64_t storage = (dif & 0x40) != 0 ? 1 : 0;
    uint32_t tariff = 0;
    uint32_t subunit = 0;
    uint8_t storage_shift = 1;
    uint8_t tariff_shift = 0;
    uint8_t subunit_shift = 0;
    const std::span<const uint8_t> dife = payload.subspan(record_pos + 1, header.dife_length);
    for (const uint8_t item : dife) {
      storage |= uint64_t(item & 0x0F) << storage_shift;
      tariff |= uint32_t((item >> 4) & 0x03) << tariff_shift;
      subunit |= uint32_t((item >> 6) & 0x01) << subunit_shift;
      storage_shift += 4;
      tariff_shift += 2;
      subunit_shift += 1;
    }
    const uint8_t vif_raw = payload[record_pos + header.vif_pos];
    const uint8_t vif_base = vif_raw & 0x7F;
    std::span<const uint8_t> custom_vif;
    if (vif_base == 0x7C) {
      custom_vif = payload.subspan(record_pos + header.plain_vif_pos, header.plain_vif_length);
    }
    const size_t vife_pos = record_pos + header.vife_pos;
    pos = record_pos + header.length;

    // For extension markers (0xFB/0xFD/0xEF/0xFF) the first VIFE is part of the
    // VIF code itself. Everything else is a combinable VIFE.
    const bool vif_extension = vif_is_extension_marker(vif_raw);
    uint16_t vif_key = vif_base;
    std::span<const uint8_t> vife = payload.subspan(vife_pos, header.vife_length);
    if (vif_extension && !vife.empty()) {
      vif_key = static_cast<uint16_t>((vif_base << 8) | (vife.front() & 0x7F));
      vife = vife.subspan(1);
    }

    MBusRecord record;
    record.pos = record_pos;
    record.dif = dif;
    record.vif_raw = vif_raw;
    record.vif = vif_base;
    // Only with the byte behind the VIF: a meter may send 7Fh or FFh without one
    record.has_vif_ext = vif_key > 0xFF;
    record.vif_ext = vif_key;
    record.dife = dife;
    record.vife = vife;
    record.custom_vif = custom_vif;
    record.storage = storage;
    record.tariff = tariff;
    record.subunit = subunit;
    record.function = dif_function_from_dif(dif);
    record.data_type = record_data_type_to_str(dif, vif_key);

    // Behind a manufacturer specific VIF the VIFEs are manufacturer specific as well (EN 13757-3:2018, 6.4.1)
    const VifeEffects vife_effects = vif_base == 0x7F ? VifeEffects{} : vife_interpret(vife.data(), vife.size());

    if ((dif & 0x0F) == 0x0D) {
      if (pos >= payload.size()) {
        ESP_LOGW(TAG, "Record parse stopped: pos=%u reason=missing LVAR dif=0x%02X vif=0x%02X",
                 static_cast<unsigned>(record_pos), dif, vif_raw);
        return false;
      }
      const uint8_t lvar = payload[pos++];
      size_t data_length = 0;
      if (!records_codec::variable_data_length(lvar, &data_length)) {
        ESP_LOGW(TAG, "Record parse stopped: pos=%u reason=unsupported LVAR dif=0x%02X vif=0x%02X LVAR=0x%02X",
                 static_cast<unsigned>(record_pos), dif, vif_raw, lvar);
        return false;
      }
      if (pos + data_length > payload.size()) {
        ESP_LOGW(TAG,
                 "Record parse stopped: pos=%u reason=truncated variable data dif=0x%02X vif=0x%02X LVAR=0x%02X "
                 "needed=%u available=%u",
                 static_cast<unsigned>(record_pos), dif, vif_raw, lvar, static_cast<unsigned>(data_length),
                 static_cast<unsigned>(payload.size() - pos));
        return false;
      }
      const uint8_t *data = payload.data() + pos;
      record.raw_data = data;
      record.raw_length = data_length;
      if (lvar <= 0xBF) {
        record.data_type = LOG_STR("lvar_ascii");
        records_codec::decode_variable_ascii(data, data_length, decoded);
        record.decoded = StringRef(decoded, data_length);
      } else if (lvar >= 0xC0 && lvar <= 0xCF) {
        record.data_type = LOG_STR("lvar_bcd");
        if (!records_codec::bcd_is_valid(data, data_length)) {
          record.decoded = MBUS_INVALID_TEXT;
        } else if (data_length <= records_codec::MAX_LVAR_BCD_LENGTH) {
          set_integer(record, records_codec::decode_bcd_le(data, data_length));
          record.bcd = true;
        }
      } else if (lvar >= 0xD0 && lvar <= 0xDF) {
        record.data_type = LOG_STR("lvar_negative_bcd");
        if (!records_codec::bcd_is_valid(data, data_length)) {
          record.decoded = MBUS_INVALID_TEXT;
        } else if (data_length <= records_codec::MAX_LVAR_BCD_LENGTH) {
          set_integer(record, records_codec::decode_lvar_negative_bcd(data, data_length));
          record.bcd = true;
        }
      } else if (lvar >= 0xE0 && lvar <= 0xEF) {
        record.data_type = LOG_STR("lvar_binary");
        // A time quantity of this form is a type M value (EN 13757-3:2018, Annex A): its last byte says how to
        // read the others, so it is no number. It is not decoded and, like a number of 8 bytes and more, shown
        // as raw bytes only.
        if (vif_is_datetime(vif_key) || vife_effects.timestamp) {
          record.data_type = LOG_STR("lvar_type_m");
        } else if (data_length <= 7) {
          set_integer(record, static_cast<int64_t>(records_codec::decode_unsigned_le(data, data_length)));
        }
      } else {
        // F0h to F6h, 16 to 64 bytes: shown as raw bytes only
        record.data_type = LOG_STR("lvar_binary");
      }
      callback(record);
      pos += data_length;
      continue;
    }

    const size_t data_length = records_codec::dif_data_length(dif);
    if (pos + data_length > payload.size()) {
      ESP_LOGW(TAG, "Record parse stopped: pos=%u reason=truncated data dif=0x%02X vif=0x%02X needed=%u available=%u",
               static_cast<unsigned>(record_pos), dif, vif_raw, static_cast<unsigned>(data_length),
               static_cast<unsigned>(payload.size() - pos));
      return false;
    }

    const uint8_t *data = payload.data() + pos;
    record.raw_data = data;
    record.raw_length = data_length;

    // Date/time records are decoded from their bit layout, not as scaled numbers. The type follows from the
    // data field, so each decoder gets exactly the bytes it reads.
    const MBusDateTimeType date_time_type = record_date_time_type(dif, vif_key, vife_effects.timestamp);
    if (date_time_type != MBusDateTimeType::MBUS_DATE_TIME_TYPE_NONE) {
      record.data_type = record_data_type_to_str(dif, vif_key, vife_effects.timestamp);
      if (date_time_type == MBusDateTimeType::MBUS_DATE_TIME_TYPE_G) {
        record.has_timestamp = decode_date_type_g(data, decoded, &record.timestamp);
      } else if (date_time_type == MBusDateTimeType::MBUS_DATE_TIME_TYPE_J) {
        decode_time_type_j(data, decoded);
      } else {
        record.has_timestamp = decode_datetime_type_f(data, data_length, decoded, &record.timestamp);
      }
      record.decoded = StringRef(decoded);
      callback(record);
      pos += data_length;
      continue;
    }

    if (records_codec::dif_is_integer(dif)) {
      // Flags and the quantities the standard marks as type A, C or D have no sign
      const bool unsigned_value = vife_effects.unsigned_value || vife_effects.bit_field || vif_is_unsigned(vif_key);
      if (unsigned_value) {
        const uint64_t magnitude = records_codec::decode_unsigned_le(data, data_length);
        record.raw_value = static_cast<int64_t>(magnitude);
        record.value = static_cast<double>(magnitude);
      } else {
        record.raw_value = records_codec::decode_signed_le(data, data_length);
        record.value = static_cast<double>(record.raw_value);
      }
      record.has_raw_value = true;
      record.has_value = true;
      // The lowest signed value says "invalid" (EN 13757-3:2018, Table A.2), unless the bits are flags. The
      // raw value stays for the binary sensors.
      if (!unsigned_value && !vif_is_bit_field(vif_key) &&
          records_codec::signed_is_invalid(record.raw_value, data_length)) {
        record.has_value = false;
        record.decoded = MBUS_INVALID_TEXT;
      }
    } else if (records_codec::dif_is_bcd(dif)) {
      if (records_codec::bcd_is_valid(data, data_length)) {
        set_integer(record, records_codec::decode_bcd_le(data, data_length));
        record.bcd = true;
      } else {
        record.decoded = MBUS_INVALID_TEXT;
      }
    } else if ((dif & 0x0F) == 0x05) {
      record.value = records_codec::decode_real32_le(data);
      record.has_value = true;
    }

    callback(record);
    pos += data_length;
  }
  return true;
}

bool MBusComponent::process_records_(std::span<const uint8_t> payload) {
#ifdef USE_MBUS_WIRED
  // The answer to a command is manufacturer specific as a rule and belongs to the caller of send_ud() only
  if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_UD) {
    ESP_LOGD(TAG, "Command response: %u bytes, not parsed as records", static_cast<unsigned>(payload.size()));
    return true;
  }
  if (!this->wired_records_expected_()) {
    ESP_LOGD(TAG, "Response: %u bytes, not parsed as records", static_cast<unsigned>(payload.size()));
    return true;
  }
#endif
  // Read even if nobody listens to the records: the result says whether they could be read, and a wired
  // readout has to find DIF 1Fh
  return this->parse_records_(payload, [this](const MBusRecord &record) {
#ifdef USE_MBUS_DUMP_RECORDS
    if (this->dump_records_enabled_) {
      log_record(record);
    }
#endif
    this->publish_record_(record);
  });
}

void MBusComponent::publish_record_(const MBusRecord &record) const {
#ifdef USE_MBUS_RECORD_PUBLISHER
  if (this->record_publisher_ != nullptr && this->record_publisher_(record)) {
    return;
  }
#endif
  ESP_LOGV(TAG, "No configured sensor matched record: dif=0x%02X vif=0x%02X storage=%" PRIu64 " tariff=%u subunit=%u",
           record.dif, record.vif, static_cast<uint64_t>(record.storage), static_cast<unsigned>(record.tariff),
           static_cast<unsigned>(record.subunit));
}

}  // namespace esphome::mbus
