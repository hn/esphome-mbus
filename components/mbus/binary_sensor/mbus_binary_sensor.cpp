#include "mbus_binary_sensor.h"

#include "esphome/core/log.h"

namespace esphome::mbus {

bool publish_binary_sensor(const MBusRecord &record, const MBusRecordKey &key, uint8_t bit,
                           binary_sensor::BinarySensor *binary_sensor) {
  if (!record.has_raw_value || !record_matches(record, key)) {
    return false;
  }
  binary_sensor->publish_state((static_cast<uint64_t>(record.raw_value) & (uint64_t(1) << bit)) != 0);
  return true;
}

void dump_binary_sensor(const char *tag, binary_sensor::BinarySensor *binary_sensor, const MBusRecordKey &key,
                        uint8_t bit) {
  binary_sensor::log_binary_sensor(tag, "  ", LOG_STR_LITERAL("Binary Sensor"), binary_sensor);
  dump_record_key(tag, key);
  ESP_LOGCONFIG(tag, "    Bit: %u", bit);
}

}  // namespace esphome::mbus
