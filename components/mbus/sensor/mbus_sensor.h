#pragma once

#include "../mbus.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome::mbus {

// Publishes the record if it is the one the key asks for and says whether it did
bool publish_sensor(const MBusRecord &record, const MBusRecordKey &key, sensor::Sensor *sensor);
void dump_sensor(const char *tag, sensor::Sensor *sensor, const MBusRecordKey &key);

}  // namespace esphome::mbus
