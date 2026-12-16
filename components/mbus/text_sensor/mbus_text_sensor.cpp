#include "mbus_text_sensor.h"

#include "../records_codec.h"

#include "esphome/core/log.h"
#include <cstdio>

namespace esphome::mbus {

bool publish_text_sensor(const MBusRecord &record, const MBusRecordKey &key, text_sensor::TextSensor *text_sensor) {
  if (!record_matches(record, key) || (record.decoded.empty() && !record.has_raw_value && !record.has_value)) {
    return false;
  }
  if (!record.decoded.empty()) {
    text_sensor->publish_state(record.decoded.c_str(), record.decoded.size());
    return true;
  }
  if (!record.has_raw_value) {
    // A real number: nine digits tell every 32 bit value apart
    char buffer[24];
    const int length = snprintf(buffer, sizeof(buffer), "%.9g", record.value);
    text_sensor->publish_state(buffer, length);
    return true;
  }
  // A whole number is published as its digits. BCD keeps every digit the meter sent, leading zeros included:
  // such a record is often an identifier (fabrication number, customer) and not a quantity.
  const size_t min_digits = record.bcd && record.raw_value >= 0 ? record.raw_length * 2 : 1;
  char buffer[records_codec::DIGITS_BUFFER_SIZE];
  text_sensor->publish_state(records_codec::format_digits(record.raw_value, min_digits, buffer, sizeof(buffer)));
  return true;
}

void dump_text_sensor(const char *tag, text_sensor::TextSensor *text_sensor, const MBusRecordKey &key) {
  text_sensor::log_text_sensor(tag, "  ", LOG_STR_LITERAL("Text Sensor"), text_sensor);
  dump_record_key(tag, key);
}

}  // namespace esphome::mbus
