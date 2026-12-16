#include "mbus_sensor.h"

#include "esphome/core/log.h"

#include <cmath>

namespace esphome::mbus {

ESPHOME_LOG_TAG(TAG, "mbus.sensor");

bool publish_sensor(const MBusRecord &record, const MBusRecordKey &key, sensor::Sensor *sensor) {
  if (!record_matches(record, key) || (!record.has_value && record.decoded.empty())) {
    return false;
  }
  if (record.has_value) {
    sensor->publish_state(record.value);
  } else if (record.has_timestamp) {
    // The float of a sensor holds seconds since 1970 in steps of 128 s: a date is exact, a time of day is not
    sensor->publish_state(static_cast<double>(record.timestamp));
  } else {
    // The meter marks the value as invalid, or the record is no number: the sensor has no value then
    ESP_LOGV(TAG, "Matched record has no number: dif=0x%02X vif=0x%02X decoded=%s", record.dif, record.vif,
             record.decoded.c_str());
    sensor->publish_state(NAN);
  }
  return true;
}

void dump_sensor(const char *tag, sensor::Sensor *sensor, const MBusRecordKey &key) {
  sensor::log_sensor(tag, "  ", LOG_STR_LITERAL("Sensor"), sensor);
  dump_record_key(tag, key);
}

}  // namespace esphome::mbus
