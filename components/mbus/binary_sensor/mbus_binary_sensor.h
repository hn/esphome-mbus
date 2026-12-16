#pragma once

#include "../mbus.h"
#include "esphome/components/binary_sensor/binary_sensor.h"

namespace esphome::mbus {

// Publishes the record if it is the one the key asks for and says whether it did
bool publish_binary_sensor(const MBusRecord &record, const MBusRecordKey &key, uint8_t bit,
                           binary_sensor::BinarySensor *binary_sensor);
void dump_binary_sensor(const char *tag, binary_sensor::BinarySensor *binary_sensor, const MBusRecordKey &key,
                        uint8_t bit);

}  // namespace esphome::mbus
