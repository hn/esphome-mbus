#include "vif_table.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace esphome::mbus {

// Names of the data field, the low nibble of the DIF (EN 13757-3:2018, Table 4)
PROGMEM_STRING_TABLE(DifDataTypes, "none", "int8", "int16", "int24", "int32", "real32", "int48", "int64", "selection",
                     "bcd2", "bcd4", "bcd6", "bcd8", "variable_length", "bcd12", "special");

MBusDateTimeType record_date_time_type(uint8_t dif, uint16_t vif_key, bool vife_timestamp) {
  const uint8_t data_field = dif & 0x0F;
  const bool date_vif = vif_key == 0x6C;
  const bool date_time_vif = vif_key == 0x6D || vif_key == 0x7D30 || vif_key == 0x7D70;
  // The date of the battery change takes its type from the data field (EN 13757-3:2018, Table 12, footnote b)
  if (data_field == 0x2 && (date_vif || vife_timestamp || vif_key == 0x7D70)) {
    return MBusDateTimeType::MBUS_DATE_TIME_TYPE_G;
  }
  if (!date_time_vif && !vife_timestamp) {
    return MBusDateTimeType::MBUS_DATE_TIME_TYPE_NONE;
  }
  switch (data_field) {
    case 0x3:
      return MBusDateTimeType::MBUS_DATE_TIME_TYPE_J;
    case 0x4:
      return MBusDateTimeType::MBUS_DATE_TIME_TYPE_F;
    case 0x6:
      return MBusDateTimeType::MBUS_DATE_TIME_TYPE_I;
    default:
      return MBusDateTimeType::MBUS_DATE_TIME_TYPE_NONE;
  }
}

const LogString *record_data_type_to_str(uint8_t dif, uint16_t vif_key, bool vife_timestamp) {
  switch (record_date_time_type(dif, vif_key, vife_timestamp)) {
    case MBusDateTimeType::MBUS_DATE_TIME_TYPE_G:
      return LOG_STR("date_type_g");
    case MBusDateTimeType::MBUS_DATE_TIME_TYPE_F:
      return LOG_STR("datetime_type_f");
    case MBusDateTimeType::MBUS_DATE_TIME_TYPE_J:
      return LOG_STR("time_type_j");
    case MBusDateTimeType::MBUS_DATE_TIME_TYPE_I:
      return LOG_STR("datetime_type_i");
    default:
      return DifDataTypes::get_log_str(dif & 0x0F, DifDataTypes::LAST_INDEX);
  }
}

bool vif_is_datetime(uint16_t vif_key) {
  return vif_key == 0x6C || vif_key == 0x6D || vif_key == 0x7D30 || vif_key == 0x7D70;
}

bool vif_is_bit_field(uint16_t vif_key) {
  // Error flags, error mask, digital output, digital input and remote control (EN 13757-3:2018, Table 14)
  if (vif_key == 0x7D17 || vif_key == 0x7D18 || vif_key == 0x7D1A || vif_key == 0x7D1B || vif_key == 0x7D1F) {
    return true;
  }
  // Manufacturer specific, with or without a code behind it
  const uint8_t vif = vif_key > 0xFF ? vif_key >> 8 : vif_key;
  return vif == 0x7F || vif == 0x6F;
}

bool vif_is_unsigned(uint16_t vif_key) {
  if ((vif_key >> 8) != 0x7D) {
    return false;
  }
  const uint8_t code = vif_key & 0x7F;
  // Identification, access codes, flags and interface parameters; 1Eh (retry) has no footnote
  if (code >= 0x08 && code <= 0x23) {
    return code != 0x1E;
  }
  // Time point second, durations and periods of storage and tariff, period of data transmission
  if ((code >= 0x2B && code <= 0x2F) || (code >= 0x31 && code <= 0x39) || (code >= 0x3C && code <= 0x3F)) {
    return true;
  }
  // Day of week, week number, parameter activation, supplier information, duration since last cumulation,
  // remaining battery life time, number of stops
  return code == 0x63 || code == 0x64 || (code >= 0x66 && code <= 0x6B) || code == 0x74 || code == 0x75;
}

#ifdef USE_MBUS_DUMP_RECORDS
PROGMEM_STRING_TABLE(VifUnits, "Wh", "J", "m3", "kg", "s", "W", "J/h", "m3/h", "m3/min", "m3/s", "kg/h", "degC", "K",
                     "bar", "datetime", "hca", "", "flags", "V", "%", "unknown");
static constexpr uint8_t MBUS_VIF_UNIT_WH = 0;
static constexpr uint8_t MBUS_VIF_UNIT_J = 1;
static constexpr uint8_t MBUS_VIF_UNIT_M3 = 2;
static constexpr uint8_t MBUS_VIF_UNIT_KG = 3;
static constexpr uint8_t MBUS_VIF_UNIT_S = 4;
static constexpr uint8_t MBUS_VIF_UNIT_W = 5;
static constexpr uint8_t MBUS_VIF_UNIT_J_H = 6;
static constexpr uint8_t MBUS_VIF_UNIT_M3_H = 7;
static constexpr uint8_t MBUS_VIF_UNIT_M3_MIN = 8;
static constexpr uint8_t MBUS_VIF_UNIT_M3_S = 9;
static constexpr uint8_t MBUS_VIF_UNIT_KG_H = 10;
static constexpr uint8_t MBUS_VIF_UNIT_DEGC = 11;
static constexpr uint8_t MBUS_VIF_UNIT_K = 12;
static constexpr uint8_t MBUS_VIF_UNIT_BAR = 13;
static constexpr uint8_t MBUS_VIF_UNIT_DATETIME = 14;
static constexpr uint8_t MBUS_VIF_UNIT_HCA = 15;
static constexpr uint8_t MBUS_VIF_UNIT_NONE = 16;
static constexpr uint8_t MBUS_VIF_UNIT_FLAGS = 17;
static constexpr uint8_t MBUS_VIF_UNIT_V = 18;
static constexpr uint8_t MBUS_VIF_UNIT_PERCENT = 19;
static constexpr uint8_t MBUS_VIF_UNIT_UNKNOWN = 20;

struct VifScaleUnit {
  double scale;
  uint16_t key;
  uint8_t unit;
};

static constexpr VifScaleUnit MBUS_VIF_SCALE_UNITS[] PROGMEM = {
    {1.0e-3, 0x00, MBUS_VIF_UNIT_WH},
    {1.0e-2, 0x01, MBUS_VIF_UNIT_WH},
    {1.0e-1, 0x02, MBUS_VIF_UNIT_WH},
    {1.0e0, 0x03, MBUS_VIF_UNIT_WH},
    {1.0e1, 0x04, MBUS_VIF_UNIT_WH},
    {1.0e2, 0x05, MBUS_VIF_UNIT_WH},
    {1.0e3, 0x06, MBUS_VIF_UNIT_WH},
    {1.0e4, 0x07, MBUS_VIF_UNIT_WH},
    {1.0e0, 0x08, MBUS_VIF_UNIT_J},
    {1.0e1, 0x09, MBUS_VIF_UNIT_J},
    {1.0e2, 0x0A, MBUS_VIF_UNIT_J},
    {1.0e3, 0x0B, MBUS_VIF_UNIT_J},
    {1.0e4, 0x0C, MBUS_VIF_UNIT_J},
    {1.0e5, 0x0D, MBUS_VIF_UNIT_J},
    {1.0e6, 0x0E, MBUS_VIF_UNIT_J},
    {1.0e7, 0x0F, MBUS_VIF_UNIT_J},
    {1.0e-6, 0x10, MBUS_VIF_UNIT_M3},
    {1.0e-5, 0x11, MBUS_VIF_UNIT_M3},
    {1.0e-4, 0x12, MBUS_VIF_UNIT_M3},
    {1.0e-3, 0x13, MBUS_VIF_UNIT_M3},
    {1.0e-2, 0x14, MBUS_VIF_UNIT_M3},
    {1.0e-1, 0x15, MBUS_VIF_UNIT_M3},
    {1.0e0, 0x16, MBUS_VIF_UNIT_M3},
    {1.0e1, 0x17, MBUS_VIF_UNIT_M3},
    {1.0e-3, 0x18, MBUS_VIF_UNIT_KG},
    {1.0e-2, 0x19, MBUS_VIF_UNIT_KG},
    {1.0e-1, 0x1A, MBUS_VIF_UNIT_KG},
    {1.0e0, 0x1B, MBUS_VIF_UNIT_KG},
    {1.0e1, 0x1C, MBUS_VIF_UNIT_KG},
    {1.0e2, 0x1D, MBUS_VIF_UNIT_KG},
    {1.0e3, 0x1E, MBUS_VIF_UNIT_KG},
    {1.0e4, 0x1F, MBUS_VIF_UNIT_KG},
    {1.0, 0x20, MBUS_VIF_UNIT_S},
    {60.0, 0x21, MBUS_VIF_UNIT_S},
    {3600.0, 0x22, MBUS_VIF_UNIT_S},
    {86400.0, 0x23, MBUS_VIF_UNIT_S},
    {1.0, 0x24, MBUS_VIF_UNIT_S},
    {60.0, 0x25, MBUS_VIF_UNIT_S},
    {3600.0, 0x26, MBUS_VIF_UNIT_S},
    {86400.0, 0x27, MBUS_VIF_UNIT_S},
    {1.0e-3, 0x28, MBUS_VIF_UNIT_W},
    {1.0e-2, 0x29, MBUS_VIF_UNIT_W},
    {1.0e-1, 0x2A, MBUS_VIF_UNIT_W},
    {1.0e0, 0x2B, MBUS_VIF_UNIT_W},
    {1.0e1, 0x2C, MBUS_VIF_UNIT_W},
    {1.0e2, 0x2D, MBUS_VIF_UNIT_W},
    {1.0e3, 0x2E, MBUS_VIF_UNIT_W},
    {1.0e4, 0x2F, MBUS_VIF_UNIT_W},
    {1.0e0, 0x30, MBUS_VIF_UNIT_J_H},
    {1.0e1, 0x31, MBUS_VIF_UNIT_J_H},
    {1.0e2, 0x32, MBUS_VIF_UNIT_J_H},
    {1.0e3, 0x33, MBUS_VIF_UNIT_J_H},
    {1.0e4, 0x34, MBUS_VIF_UNIT_J_H},
    {1.0e5, 0x35, MBUS_VIF_UNIT_J_H},
    {1.0e6, 0x36, MBUS_VIF_UNIT_J_H},
    {1.0e7, 0x37, MBUS_VIF_UNIT_J_H},
    {1.0e-6, 0x38, MBUS_VIF_UNIT_M3_H},
    {1.0e-5, 0x39, MBUS_VIF_UNIT_M3_H},
    {1.0e-4, 0x3A, MBUS_VIF_UNIT_M3_H},
    {1.0e-3, 0x3B, MBUS_VIF_UNIT_M3_H},
    {1.0e-2, 0x3C, MBUS_VIF_UNIT_M3_H},
    {1.0e-1, 0x3D, MBUS_VIF_UNIT_M3_H},
    {1.0e0, 0x3E, MBUS_VIF_UNIT_M3_H},
    {1.0e1, 0x3F, MBUS_VIF_UNIT_M3_H},
    {1.0e-7, 0x40, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-6, 0x41, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-5, 0x42, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-4, 0x43, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-3, 0x44, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-2, 0x45, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-1, 0x46, MBUS_VIF_UNIT_M3_MIN},
    {1.0e0, 0x47, MBUS_VIF_UNIT_M3_MIN},
    {1.0e-9, 0x48, MBUS_VIF_UNIT_M3_S},
    {1.0e-8, 0x49, MBUS_VIF_UNIT_M3_S},
    {1.0e-7, 0x4A, MBUS_VIF_UNIT_M3_S},
    {1.0e-6, 0x4B, MBUS_VIF_UNIT_M3_S},
    {1.0e-5, 0x4C, MBUS_VIF_UNIT_M3_S},
    {1.0e-4, 0x4D, MBUS_VIF_UNIT_M3_S},
    {1.0e-3, 0x4E, MBUS_VIF_UNIT_M3_S},
    {1.0e-2, 0x4F, MBUS_VIF_UNIT_M3_S},
    {1.0e-3, 0x50, MBUS_VIF_UNIT_KG_H},
    {1.0e-2, 0x51, MBUS_VIF_UNIT_KG_H},
    {1.0e-1, 0x52, MBUS_VIF_UNIT_KG_H},
    {1.0e0, 0x53, MBUS_VIF_UNIT_KG_H},
    {1.0e1, 0x54, MBUS_VIF_UNIT_KG_H},
    {1.0e2, 0x55, MBUS_VIF_UNIT_KG_H},
    {1.0e3, 0x56, MBUS_VIF_UNIT_KG_H},
    {1.0e4, 0x57, MBUS_VIF_UNIT_KG_H},
    {1.0e-3, 0x58, MBUS_VIF_UNIT_DEGC},
    {1.0e-2, 0x59, MBUS_VIF_UNIT_DEGC},
    {1.0e-1, 0x5A, MBUS_VIF_UNIT_DEGC},
    {1.0e0, 0x5B, MBUS_VIF_UNIT_DEGC},
    {1.0e-3, 0x5C, MBUS_VIF_UNIT_DEGC},
    {1.0e-2, 0x5D, MBUS_VIF_UNIT_DEGC},
    {1.0e-1, 0x5E, MBUS_VIF_UNIT_DEGC},
    {1.0e0, 0x5F, MBUS_VIF_UNIT_DEGC},
    {1.0e-3, 0x60, MBUS_VIF_UNIT_K},
    {1.0e-2, 0x61, MBUS_VIF_UNIT_K},
    {1.0e-1, 0x62, MBUS_VIF_UNIT_K},
    {1.0e0, 0x63, MBUS_VIF_UNIT_K},
    {1.0e-3, 0x64, MBUS_VIF_UNIT_DEGC},
    {1.0e-2, 0x65, MBUS_VIF_UNIT_DEGC},
    {1.0e-1, 0x66, MBUS_VIF_UNIT_DEGC},
    {1.0e0, 0x67, MBUS_VIF_UNIT_DEGC},
    {1.0e-3, 0x68, MBUS_VIF_UNIT_BAR},
    {1.0e-2, 0x69, MBUS_VIF_UNIT_BAR},
    {1.0e-1, 0x6A, MBUS_VIF_UNIT_BAR},
    {1.0e0, 0x6B, MBUS_VIF_UNIT_BAR},
    {1.0, 0x6C, MBUS_VIF_UNIT_DATETIME},
    {1.0, 0x6D, MBUS_VIF_UNIT_DATETIME},
    {1.0, 0x6E, MBUS_VIF_UNIT_HCA},
    {1.0, 0x70, MBUS_VIF_UNIT_S},
    {60.0, 0x71, MBUS_VIF_UNIT_S},
    {3600.0, 0x72, MBUS_VIF_UNIT_S},
    {86400.0, 0x73, MBUS_VIF_UNIT_S},
    {1.0, 0x74, MBUS_VIF_UNIT_S},
    {60.0, 0x75, MBUS_VIF_UNIT_S},
    {3600.0, 0x76, MBUS_VIF_UNIT_S},
    {86400.0, 0x77, MBUS_VIF_UNIT_S},
    {1.0, 0x78, MBUS_VIF_UNIT_NONE},
    {1.0, 0x79, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7A, MBUS_VIF_UNIT_NONE},
    // Standard VIF FDh extensions (EN 13757-3:2018, Table 14).
    {1.0, 0x7D08, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D09, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D0B, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D0C, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D0F, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D10, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D11, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D17, MBUS_VIF_UNIT_FLAGS},
    {1.0, 0x7D1B, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D2C, MBUS_VIF_UNIT_S},
    {60.0, 0x7D31, MBUS_VIF_UNIT_S},
    {1.0e-2, 0x7D47, MBUS_VIF_UNIT_V},
    {1.0, 0x7D61, MBUS_VIF_UNIT_NONE},
    {1.0, 0x7D66, MBUS_VIF_UNIT_NONE},
    {3600.0, 0x7D6C, MBUS_VIF_UNIT_S},
    {1.0, 0x7D30, MBUS_VIF_UNIT_DATETIME},
    {1.0, 0x7D70, MBUS_VIF_UNIT_DATETIME},
    // Remaining battery life time, in days
    {86400.0, 0x7D74, MBUS_VIF_UNIT_S},
    // VIF=0xFB extension: relative humidity
    {1.0e-1, 0x7B1A, MBUS_VIF_UNIT_PERCENT},
    {1.0e0, 0x7B1B, MBUS_VIF_UNIT_PERCENT},
};

bool vif_scale_unit(uint16_t vif_key, double *scale, const LogString **unit) {
  for (const auto &entry : MBUS_VIF_SCALE_UNITS) {
    if (progmem_read_uint16(&entry.key) != vif_key) {
      continue;
    }
    VifScaleUnit item;
    progmem_memcpy(&item, &entry, sizeof(item));
    *scale = item.scale;
    *unit = VifUnits::get_log_str(item.unit, MBUS_VIF_UNIT_UNKNOWN);
    return !vif_is_datetime(vif_key);
  }
  *scale = 1.0;
  *unit = VifUnits::get_log_str(MBUS_VIF_UNIT_UNKNOWN, MBUS_VIF_UNIT_UNKNOWN);
  return false;
}

#endif  // USE_MBUS_DUMP_RECORDS

bool vif_is_extension_marker(uint8_t vif_raw) {
  const uint8_t code = vif_raw & 0x7F;
  return code == 0x7B || code == 0x7D || code == 0x6F || code == 0x7F;
}

#ifdef USE_MBUS_DUMP_RECORDS
const LogString *vife_combinable_to_str(uint8_t vife) {
  const uint8_t code = vife & 0x7F;
  if (code >= 0x70 && code <= 0x77) {
    return LOG_STR("multiply_correction");
  }
  if (code >= 0x78 && code <= 0x7B) {
    return LOG_STR("additive_correction");
  }
  // E100 uf1b and E110 1f1b
  if ((code & 0x72) == 0x42 || (code & 0x7A) == 0x6A) {
    return LOG_STR("datetime_of");
  }
  switch (code) {
    case 0x7D:
      return LOG_STR("multiply_1000");
    case 0x39:
      return LOG_STR("start_datetime_of");
    case 0x3B:
      return LOG_STR("forward_flow");
    case 0x3C:
      return LOG_STR("backward_flow");
    case 0x20:
      return LOG_STR("per_second");
    case 0x21:
      return LOG_STR("per_minute");
    case 0x22:
      return LOG_STR("per_hour");
    case 0x23:
      return LOG_STR("per_day");
    case 0x24:
      return LOG_STR("per_week");
    case 0x25:
      return LOG_STR("per_month");
    case 0x26:
      return LOG_STR("per_year");
    default:
      return nullptr;
  }
}

const LogString *vife_extension_to_str(uint8_t vife) {
  switch (vife & 0x7F) {
    case 0x01:
      return LOG_STR("phase_l1");
    case 0x02:
      return LOG_STR("phase_l2");
    case 0x03:
      return LOG_STR("phase_l3");
    case 0x04:
      return LOG_STR("neutral");
    case 0x05:
      return LOG_STR("phase_l1_l2");
    case 0x06:
      return LOG_STR("phase_l2_l3");
    case 0x07:
      return LOG_STR("phase_l3_l1");
    case 0x08:
      return LOG_STR("quadrant_q1");
    case 0x09:
      return LOG_STR("quadrant_q2");
    case 0x0A:
      return LOG_STR("quadrant_q3");
    case 0x0B:
      return LOG_STR("quadrant_q4");
    case 0x0C:
      return LOG_STR("delta_import_export");
    case 0x10:
      return LOG_STR("absolute_count");
    case 0x11:
      return LOG_STR("data_type_c");
    case 0x12:
      return LOG_STR("data_type_d");
    default:
      return nullptr;
  }
}

#endif  // USE_MBUS_DUMP_RECORDS

VifeEffects vife_interpret(const uint8_t *vife, size_t count, char *flags, size_t flags_size) {
  VifeEffects effects;
  if (flags_size == 0) {
    flags = nullptr;
  }
  if (flags != nullptr) {
    flags[0] = '\0';
  }
#ifdef USE_MBUS_DUMP_RECORDS
  size_t length = 0;
  auto add_flag = [flags, flags_size, &length](const LogString *name) {
    if (name == nullptr || flags == nullptr) {
      return;
    }
    // The name is a flash string on ESP8266
    char buffer[32];
    ESPHOME_strncpy_P(buffer, LOG_STR_ARG(name), sizeof(buffer) - 1);
    buffer[sizeof(buffer) - 1] = '\0';
    const int written = std::snprintf(flags + length, flags_size - length, length == 0 ? "%s" : ",%s", buffer);
    if (written > 0) {
      length = std::min(flags_size - 1, length + static_cast<size_t>(written));
    }
  };
#define MBUS_ADD_FLAG(name) add_flag(name)
#else
#define MBUS_ADD_FLAG(name)
#endif
  for (size_t i = 0; i < count; i++) {
    const uint8_t code = vife[i] & 0x7F;
    if (code == 0x7F) {
      MBUS_ADD_FLAG(LOG_STR("manufacturer_specific"));
      break;
    }
    if (code == 0x7C) {
      if (++i >= count) {
        break;
      }
      MBUS_ADD_FLAG(vife_extension_to_str(vife[i]));
      if ((vife[i] & 0x7F) == 0x11) {
        effects.unsigned_value = true;
      } else if ((vife[i] & 0x7F) == 0x12) {
        effects.bit_field = true;
      }
      continue;
    }
    MBUS_ADD_FLAG(vife_combinable_to_str(code));
    if (code >= 0x70 && code <= 0x77) {
      effects.factor *= std::pow(10.0, static_cast<int>(code & 0x07) - 6);
    } else if (code >= 0x78 && code <= 0x7B) {
      // The record holds the additive constant itself, in 10^(nn-3) units of the VIF (Table 15, footnote g)
      effects.factor *= std::pow(10.0, static_cast<int>(code & 0x03) - 3);
    } else if (code == 0x7D) {
      effects.factor *= 1000.0;
    } else if (code == 0x39 || (code & 0x72) == 0x42 || (code & 0x7A) == 0x6A) {
      effects.timestamp = true;
    }
  }
#undef MBUS_ADD_FLAG
  return effects;
}

// Two-digit years 81 to 99 belong to the 20th century (EN 13757-3:2018, Table A.5, footnote a)
static int year_from_two_digits(int year) { return year <= 80 ? 2000 + year : 1900 + year; }

// Days since 1970-01-01 of a date of the Gregorian calendar
static int64_t days_from_civil(int year, unsigned month, unsigned day) {
  year -= month <= 2;
  const int era = (year >= 0 ? year : year - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(year - era * 400);
  const unsigned doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + static_cast<int>(doe) - 719468;
}

// Text of a date or time that the meter sends with its invalid flag or out of range
static void set_invalid(char *out) {
  static constexpr char INVALID[] = "invalid";
  std::memcpy(out, INVALID, sizeof(INVALID));
}

static void set_timestamp(int64_t *timestamp, int year, int month, int day, int hour, int min, int sec) {
  if (timestamp != nullptr) {
    *timestamp = days_from_civil(year, month, day) * 86400 + hour * 3600 + min * 60 + sec;
  }
}

// EN 13757-3:2018, Table A.6, type G date: 2 bytes.
//   lo: YYYd dddd  -> day (bits 0..4), year low 3 bits (bits 5..7)
//   hi: YYYY mmmm  -> month (bits 0..3), year high 4 bits (bits 4..7)
bool decode_date_type_g(const uint8_t *data, char *out, int64_t *timestamp) {
  const uint8_t lo = data[0];
  const uint8_t hi = data[1];
  const int day = lo & 0x1F;
  const int month = hi & 0x0F;
  const int year = ((lo & 0xE0) >> 5) + ((hi & 0xF0) >> 1);
  if (day < 1 || day > 31 || month < 1 || month > 12 || year > 99) {
    set_invalid(out);
    return false;
  }
  std::snprintf(out, MBUS_DATE_TIME_TEXT_SIZE, "%04d-%02d-%02d", year_from_two_digits(year), month, day);
  set_timestamp(timestamp, year_from_two_digits(year), month, day, 0, 0, 0);
  return true;
}

// EN 13757-3:2018, Table A.5, type F date and time: 4 bytes.
//   b0: I.mmmmmm -> minute (bits 0..5), time invalid (bit 7)
//   b1: SHHhhhhh -> hour (bits 0..4), hundred year (bits 5..6), summer time (bit 7)
//   b2/b3: same layout as the type G date
// Table A.8, type I: 6 bytes with the second in b0, the time invalid bit in b1 (bit 7) and the date and time
// moved up by one byte; it has no hundred year.
bool decode_datetime_type_f(const uint8_t *data, size_t length, char *out, int64_t *timestamp) {
  if (length == 6) {
    const int sec = data[0] & 0x3F;
    const int min = data[1] & 0x3F;
    const int hour = data[2] & 0x1F;
    const uint8_t date_lo = data[3];
    const uint8_t date_hi = data[4];
    const int day = date_lo & 0x1F;
    const int month = date_hi & 0x0F;
    // 127 says "not specified"; anything else above 99 is not a year
    const int two_digit_year = ((date_lo & 0xE0) >> 5) + ((date_hi & 0xF0) >> 1);
    const int year = 2000 + two_digit_year;
    if ((data[1] & 0x80) != 0 || sec > 59 || min > 59 || hour > 23 || day < 1 || day > 31 || month < 1 || month > 12 ||
        two_digit_year > 99) {
      set_invalid(out);
      return false;
    }
    std::snprintf(out, MBUS_DATE_TIME_TEXT_SIZE, "%04d-%02d-%02dT%02d:%02d:%02d", year, month, day, hour, min, sec);
    set_timestamp(timestamp, year, month, day, hour, min, sec);
    return true;
  }

  const int min = data[0] & 0x3F;
  const int hour = data[1] & 0x1F;
  const int hundred_year = (data[1] >> 5) & 0x03;
  const uint8_t date_lo = data[2];
  const uint8_t date_hi = data[3];
  const int day = date_lo & 0x1F;
  const int month = date_hi & 0x0F;
  const int two_digit_year = ((date_lo & 0xE0) >> 5) + ((date_hi & 0xF0) >> 1);
  if ((data[0] & 0x80) != 0 || min > 59 || hour > 23 || day < 1 || day > 31 || month < 1 || month > 12 ||
      two_digit_year > 99) {
    set_invalid(out);
    return false;
  }
  // Meters with a two-digit year leave the hundred year at 0
  const int year =
      hundred_year == 0 ? year_from_two_digits(two_digit_year) : 1900 + 100 * hundred_year + two_digit_year;
  std::snprintf(out, MBUS_DATE_TIME_TEXT_SIZE, "%04d-%02d-%02dT%02d:%02d", year, month, day, hour, min);
  set_timestamp(timestamp, year, month, day, hour, min, 0);
  return true;
}

// EN 13757-3:2018, Table A.9, type J time: second, minute and hour in one byte each
bool decode_time_type_j(const uint8_t *data, char *out) {
  const int sec = data[0] & 0x3F;
  const int min = data[1] & 0x3F;
  const int hour = data[2] & 0x1F;
  if (sec > 59 || min > 59 || hour > 23) {
    set_invalid(out);
    return false;
  }
  std::snprintf(out, MBUS_DATE_TIME_TEXT_SIZE, "%02d:%02d:%02d", hour, min, sec);
  return true;
}

}  // namespace esphome::mbus
