#pragma once

#include <cstddef>
#include <cstdint>

// CI fields and what follows from them: the header of the transport layer, the length of an Extended Link
// Layer. The same on the wired and on the wireless side. Header-only and free of ESPHome dependencies.
namespace esphome::mbus::ci_codec {

// Selection of a device by its secondary address (EN 13757-7:2018, Table 2 and 8.4)
static constexpr uint8_t CI_SELECT = 0x52;

// Answers of a meter (EN 13757-7:2018, Table 2), each without, with the short and with the long header of the
// transport layer: general application error (EN 13757-3:2018, 10.3), alarm, full frame and compact frame
// (EN 13757-3:2018, Table G.2). 73h and 77h were the fixed data structure of older editions of the standard, 76h
// and 77h their variants with the most significant byte first; today 73h is the compact frame and 76h and 77h
// are reserved, so 76h is not read.
static constexpr uint8_t CI_ERROR_NO_HEADER = 0x70;
static constexpr uint8_t CI_ERROR_SHORT = 0x6E;
static constexpr uint8_t CI_ERROR_LONG = 0x6F;
static constexpr uint8_t CI_ALARM_NO_HEADER = 0x71;
static constexpr uint8_t CI_ALARM_SHORT = 0x74;
static constexpr uint8_t CI_ALARM_LONG = 0x75;
static constexpr uint8_t CI_FULL_NO_HEADER = 0x78;
static constexpr uint8_t CI_FULL_SHORT = 0x7A;
static constexpr uint8_t CI_FULL_LONG = 0x72;
static constexpr uint8_t CI_COMPACT_NO_HEADER = 0x79;
static constexpr uint8_t CI_COMPACT_SHORT = 0x7B;
static constexpr uint8_t CI_COMPACT_LONG = 0x73;

// Extended Link Layer of wireless frames (EN 13757-4:2019, 13.2.2 to 13.2.5): 8Ch with CC and ACC, 8Dh with a
// session number and a payload CRC behind them, 8Eh with a destination address, 8Fh with all of these
static constexpr uint8_t CI_ELL_FIRST = 0x8C;
static constexpr uint8_t CI_ELL_LAST = 0x8F;

// Authentication and Fragmentation Sublayer (EN 13757-7:2018, clause 6)
static constexpr uint8_t CI_AFL = 0x90;

// Application protocols of the manufacturer (EN 13757-3:2018, 13)
static constexpr uint8_t CI_MANUFACTURER_FIRST = 0xA0;
static constexpr uint8_t CI_MANUFACTURER_LAST = 0xB7;

// Short header: access number, status, configuration field (EN 13757-7:2018, 7.3). Long header: identification
// number, manufacturer, version and device type in front of that (7.4).
static constexpr size_t TPL_SHORT_HEADER_LENGTH = 4;
static constexpr size_t TPL_LONG_HEADER_LENGTH = 12;

// Header of the transport layer behind the CI field of an answer
inline size_t tpl_header_size(uint8_t ci) {
  switch (ci) {
    case CI_ERROR_LONG:
    case CI_ALARM_LONG:
    case CI_FULL_LONG:
    case CI_COMPACT_LONG:
      return TPL_LONG_HEADER_LENGTH;
    case CI_ERROR_SHORT:
    case CI_ALARM_SHORT:
    case CI_FULL_SHORT:
    case CI_COMPACT_SHORT:
      return TPL_SHORT_HEADER_LENGTH;
    default:
      return 0;
  }
}

inline bool is_compact_frame(uint8_t ci) {
  return ci == CI_COMPACT_NO_HEADER || ci == CI_COMPACT_SHORT || ci == CI_COMPACT_LONG;
}

inline bool is_application_error(uint8_t ci) {
  return ci == CI_ERROR_NO_HEADER || ci == CI_ERROR_SHORT || ci == CI_ERROR_LONG;
}

// First error byte of an application error, which sits behind the header of its CI field; 0 (unspecified error)
// if there is none (EN 13757-3:2018, Table 21). data points behind the CI field.
inline uint8_t first_error_byte(uint8_t ci, const uint8_t *data, size_t length) {
  const size_t header = tpl_header_size(ci);
  return data != nullptr && length > header ? data[header] : 0x00;
}

inline bool is_ell(uint8_t ci) { return ci >= CI_ELL_FIRST && ci <= CI_ELL_LAST; }

// Bytes of an Extended Link Layer behind its CI field
inline size_t ell_length(uint8_t ci) {
  static constexpr uint8_t LENGTHS[] = {2, 8, 10, 16};
  return is_ell(ci) ? LENGTHS[ci - CI_ELL_FIRST] : 0;
}

// 8Dh and 8Fh end with the session number and the payload CRC
inline bool ell_has_session(uint8_t ci) { return is_ell(ci) && (ci & 0x01) != 0; }

// 8Eh and 8Fh carry a second address: CC, ACC, manufacturer, then the identification number
inline bool ell_has_address(uint8_t ci) { return is_ell(ci) && (ci & 0x02) != 0; }

}  // namespace esphome::mbus::ci_codec
