#include "mbus.h"
#include "records_codec.h"

#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

#include <algorithm>
#include <cstdio>

namespace esphome::mbus {

void manufacturer_to_str(uint16_t manufacturer, char *out) {
  out[0] = static_cast<char>(((manufacturer >> 10) & 0x1F) + 0x40);
  out[1] = static_cast<char>(((manufacturer >> 5) & 0x1F) + 0x40);
  out[2] = static_cast<char>((manufacturer & 0x1F) + 0x40);
  out[3] = '\0';
}

// In the order of MBusResult
PROGMEM_STRING_TABLE(MBusResults, "ok", "ack", "busy", "no response", "invalid response", "invalid request",
                     "application error", "not decoded", "security error", "not ready", "unknown");

const LogString *mbus_result_to_str(MBusResult result) {
  return MBusResults::get_log_str(static_cast<uint8_t>(result), MBusResults::LAST_INDEX);
}

ByteView manufacturer_data(std::span<const uint8_t> data) {
  const size_t offset = records_codec::manufacturer_data_offset(data.data(), data.size());
  return {data.data() + offset, data.size() - offset};
}

uint8_t application_error_code(std::span<const uint8_t> data) { return data.empty() ? 0x00 : data[0]; }

void MBusComponent::report_received_(MBusResult result, uint8_t ci, std::span<const uint8_t> x,
                                     std::span<const uint8_t> data, const MBusReceiveMeta &meta) {
  this->receive_callbacks_.call(result, ci, ByteView(x.data(), x.size()), ByteView(data.data(), data.size()), meta.rssi,
                                meta.freq_offset, meta.lqi);
}

// Function field of the DIF (EN 13757-3:2018, Table 7)
PROGMEM_STRING_TABLE(RecordFunctions, "instantaneous", "maximum", "minimum", "value_during_error", "unknown");

const LogString *mbus_record_function_to_str(MBusRecordFunction function) {
  return RecordFunctions::get_log_str(static_cast<uint8_t>(function), RecordFunctions::LAST_INDEX);
}

bool record_matches(const MBusRecord &record, const MBusRecordKey &key) {
  if (record.dif != key.dif || record.vif != key.vif) {
    return false;
  }
  if ((key.fields & MBUS_RECORD_KEY_FUNCTION) != 0 && record.function != key.function) {
    return false;
  }
  // Always compared: a record with another storage number, tariff or subunit, with other VIFEs, or with some
  // where the key has none, is another quantity
  if (record.storage != key.storage || record.tariff != key.tariff || record.subunit != key.subunit) {
    return false;
  }
  // The same for the code behind an extension VIF; a key without vif_ext has 0 there
  if ((record.has_vif_ext ? record.vif_ext : 0) != key.vif_ext) {
    return false;
  }
  return std::equal(record.vife.begin(), record.vife.end(), key.vife.begin(), key.vife.begin() + key.vife_count);
}

void dump_record_key(const char *tag, const MBusRecordKey &key) {
  ESP_LOGCONFIG(tag,
                "    DIF: 0x%02X\n"
                "    VIF: 0x%02X",
                key.dif, key.vif);
  if (key.vif_ext != 0) {
    ESP_LOGCONFIG(tag, "    VIF extension: 0x%04X", key.vif_ext);
  }
  if ((key.fields & MBUS_RECORD_KEY_FUNCTION) != 0) {
    ESP_LOGCONFIG(tag, "    Function: %s", LOG_STR_ARG(mbus_record_function_to_str(key.function)));
  }
  if (key.storage != 0) {
    ESP_LOGCONFIG(tag, "    Storage: %u", static_cast<unsigned>(key.storage));
  }
  if (key.tariff != 0) {
    ESP_LOGCONFIG(tag, "    Tariff: %u", static_cast<unsigned>(key.tariff));
  }
  if (key.subunit != 0) {
    ESP_LOGCONFIG(tag, "    Subunit: %u", static_cast<unsigned>(key.subunit));
  }
  if (key.vife_count != 0) {
    // "0x00," for each
    char vife[5 * sizeof(key.vife) + 1];
    vife[0] = '\0';
    for (size_t i = 0; i < key.vife_count; i++) {
      std::snprintf(vife + 5 * i, sizeof(vife) - 5 * i, i + 1 < key.vife_count ? "0x%02X," : "0x%02X", key.vife[i]);
    }
    ESP_LOGCONFIG(tag, "    VIFE: [%s]", vife);
  }
}

}  // namespace esphome::mbus
