#pragma once

#include "../mbus.h"
#include "esphome/components/text_sensor/text_sensor.h"

namespace esphome::mbus {

// Publishes the record if it is the one the key asks for and says whether it did
bool publish_text_sensor(const MBusRecord &record, const MBusRecordKey &key, text_sensor::TextSensor *text_sensor);
void dump_text_sensor(const char *tag, text_sensor::TextSensor *text_sensor, const MBusRecordKey &key);

}  // namespace esphome::mbus
