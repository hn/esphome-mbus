#pragma once

#include <algorithm>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <limits>

namespace esphome::mbus::records_codec {

// A record has up to 10 DIFEs and up to 10 VIFEs (EN 13757-3:2018, 6.3.7 and 6.4.1)
static constexpr size_t MAX_EXTENSIONS = 10;

// Length of the data from the data field of the DIF (EN 13757-3:2018, Table 4); 0 for the variable length
// code Dh, whose length is the LVAR byte
inline size_t dif_data_length(uint8_t dif) {
  switch (dif & 0x0F) {
    case 0x0:
    case 0x8:
      return 0;
    case 0x1:
    case 0x9:
      return 1;
    case 0x2:
    case 0xA:
      return 2;
    case 0x3:
    case 0xB:
      return 3;
    case 0x4:
    case 0x5:
    case 0xC:
      return 4;
    case 0x6:
    case 0xE:
      return 6;
    case 0x7:
      return 8;
    default:
      return 0;
  }
}

inline bool dif_is_integer(uint8_t dif) {
  const uint8_t data_field = dif & 0x0F;
  return (data_field >= 0x1 && data_field <= 0x4) || data_field == 0x6 || data_field == 0x7;
}

inline bool dif_is_bcd(uint8_t dif) {
  const uint8_t data_field = dif & 0x0F;
  return (data_field >= 0x9 && data_field <= 0xC) || data_field == 0xE;
}

// Writes a whole number as text, filled with leading zeros up to min_digits. Returns the start of the text inside
// buffer; DIGITS_BUFFER_SIZE holds any int64_t with up to 24 digits.
static constexpr size_t DIGITS_BUFFER_SIZE = 26;
inline const char *format_digits(int64_t value, size_t min_digits, char *buffer, size_t size) {
  if (size == 0) {
    return "";
  }
  const bool negative = value < 0;
  uint64_t magnitude = negative ? ~static_cast<uint64_t>(value) + 1 : static_cast<uint64_t>(value);
  char *pos = buffer + size;
  *--pos = '\0';
  size_t digits = 0;
  do {
    if (pos == buffer) {
      return pos;
    }
    *--pos = static_cast<char>('0' + magnitude % 10);
    magnitude /= 10;
    digits++;
  } while (magnitude != 0 || digits < min_digits);
  if (negative && pos != buffer) {
    *--pos = '-';
  }
  return pos;
}

inline uint64_t decode_unsigned_le(const uint8_t *data, size_t length) {
  uint64_t value = 0;
  for (size_t i = 0; i < length; i++) {
    value |= uint64_t(data[i]) << (8 * i);
  }
  return value;
}

// True for the value that marks a signed integer of this length as invalid: the lowest one, -2^(bits-1)
// (EN 13757-3:2018, Table A.2)
inline bool signed_is_invalid(int64_t value, size_t length) {
  return length >= 1 && length <= 8 && value == static_cast<int64_t>(UINT64_MAX << (8 * length - 1));
}

inline int64_t decode_signed_le(const uint8_t *data, size_t length) {
  const uint64_t value = decode_unsigned_le(data, length);
  if (length == 0 || (data[length - 1] & 0x80) == 0) {
    return static_cast<int64_t>(value);
  }
  const uint64_t mask = length >= 8 ? UINT64_MAX : ((uint64_t(1) << (length * 8)) - 1);
  const uint64_t magnitude = ((~value) & mask) + 1;
  if (magnitude == (uint64_t(1) << 63)) {
    return std::numeric_limits<int64_t>::min();
  }
  return -static_cast<int64_t>(magnitude);
}

// True if the BCD digits form a number (EN 13757-3:2018, Table A.1): Ah to Eh in any digit position signal an
// invalid value, Fh is allowed in the most significant digit only, where it marks a negative number
inline bool bcd_is_valid(const uint8_t *data, size_t length) {
  for (size_t i = 0; i < length; i++) {
    const uint8_t high = data[i] >> 4;
    const uint8_t low = data[i] & 0x0F;
    if (low > 9 || (high > 9 && (high != 0x0F || i != length - 1))) {
      return false;
    }
  }
  return true;
}

// EN 13757-3 BCD: each byte holds two decimal digits (high nibble, low nibble). A high
// nibble of 0xF in the most significant byte marks the whole value as negative.
inline int64_t decode_bcd_le(const uint8_t *data, size_t length) {
  int64_t value = 0;
  for (size_t i = length; i > 0; i--) {
    value *= 10;
    const uint8_t high = data[i - 1] >> 4;
    if (high < 0x0A) {
      value += high;
    }
    value = value * 10 + (data[i - 1] & 0x0F);
  }
  if (length > 0 && (data[length - 1] >> 4) == 0x0F) {
    value *= -1;
  }
  return value;
}

// DIF=0x0D LVAR class 0xD0-0xDF ("negative BCD"): the LVAR length code itself already
// signals a negative value, so the BCD payload is expected to hold plain digits, without
// its own 0xF sign nibble. Only negate here if decode_bcd_le() did not already do so from
// such a sign nibble, to avoid cancelling out a genuine negative encoding.
inline int64_t decode_lvar_negative_bcd(const uint8_t *data, size_t length) {
  const int64_t decoded = decode_bcd_le(data, length);
  return decoded > 0 ? -decoded : decoded;
}

inline double decode_real32_le(const uint8_t *data) {
  uint32_t raw = decode_unsigned_le(data, 4);
  float value;
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

// Data length behind an LVAR byte (EN 13757-3:2018, Table 5). A BCD number has (LVAR - C0h) * 2 digits, two in
// a byte. The BCD ranges are taken up to CFh and DFh, although the table ends them at C9h and D9h.
inline bool variable_data_length(uint8_t lvar, size_t *length) {
  if (lvar <= 0xBF) {
    *length = lvar;
    return true;
  }
  if (lvar >= 0xC0 && lvar <= 0xCF) {
    *length = lvar - 0xC0;
    return true;
  }
  if (lvar >= 0xD0 && lvar <= 0xDF) {
    *length = lvar - 0xD0;
    return true;
  }
  if (lvar >= 0xE0 && lvar <= 0xEF) {
    *length = lvar - 0xE0;
    return true;
  }
  // Binary numbers of 16, 20, 24, 28 and 32 bytes, then 48 and 64 bytes; the codes behind are reserved
  if (lvar >= 0xF0 && lvar <= 0xF4) {
    *length = 4 * (lvar - 0xEC);
    return true;
  }
  if (lvar == 0xF5) {
    *length = 48;
    return true;
  }
  if (lvar == 0xF6) {
    *length = 64;
    return true;
  }
  return false;
}

// Longest BCD number behind an LVAR byte that is read as a number: the 18 digits of Table 5 fit into an int64_t
static constexpr size_t MAX_LVAR_BCD_LENGTH = 9;

// Longest text of a record: LVAR 00h to BFh is its length (EN 13757-3:2018, Table 5)
static constexpr size_t MAX_ASCII_LENGTH = 0xBF;

// Text is sent with its last character first. out takes length + 1 bytes.
inline void decode_variable_ascii(const uint8_t *data, size_t length, char *out) {
  for (size_t i = 0; i < length; i++) {
    out[i] = static_cast<char>(data[length - 1 - i]);
  }
  out[length] = '\0';
}

// Longest plain text VIF that is read
static constexpr size_t MAX_PLAIN_VIF_LENGTH = 128;

enum class HeaderResult : uint8_t {
  HEADER_RESULT_OK,
  HEADER_RESULT_TRUNCATED_DIFE,
  HEADER_RESULT_TOO_MANY_DIFES,
  HEADER_RESULT_MISSING_VIF,
  HEADER_RESULT_MISSING_PLAIN_VIF_LENGTH,
  HEADER_RESULT_PLAIN_VIF_TOO_LONG,
  HEADER_RESULT_TRUNCATED_PLAIN_VIF,
  HEADER_RESULT_TRUNCATED_VIFE,
  HEADER_RESULT_TOO_MANY_VIFES,
};

// The parts of the header of a record, as offsets from its DIF. The DIFEs start at 1.
struct RecordHeader {
  size_t dife_length{0};
  size_t vif_pos{0};
  size_t vife_pos{0};
  size_t vife_length{0};
  // The characters of a plain text VIF, behind their length byte; in front of the VIFEs or behind them
  size_t plain_vif_pos{0};
  size_t plain_vif_length{0};
  // DIF, DIFEs, VIF, the text of a plain text VIF and VIFEs
  size_t length{0};
};

// The VIFEs behind a VIF or behind the text of a plain text VIF, from pos on; header->length is their end
inline HeaderResult parse_vifes(const uint8_t *data, size_t length, size_t pos, uint8_t vif, RecordHeader *header) {
  header->vife_pos = pos;
  uint8_t extension = vif & 0x80;
  while (extension != 0) {
    if (pos >= length) {
      return HeaderResult::HEADER_RESULT_TRUNCATED_VIFE;
    }
    if (pos - header->vife_pos >= MAX_EXTENSIONS) {
      return HeaderResult::HEADER_RESULT_TOO_MANY_VIFES;
    }
    extension = data[pos++] & 0x80;
  }
  header->vife_length = pos - header->vife_pos;
  header->length = std::max(header->length, pos);
  return HeaderResult::HEADER_RESULT_OK;
}

// The length byte and the characters of a plain text VIF, from pos on; header->length is their end
inline HeaderResult parse_plain_vif(const uint8_t *data, size_t length, size_t pos, RecordHeader *header) {
  if (pos >= length) {
    return HeaderResult::HEADER_RESULT_MISSING_PLAIN_VIF_LENGTH;
  }
  const size_t text_length = data[pos++];
  if (text_length > MAX_PLAIN_VIF_LENGTH) {
    return HeaderResult::HEADER_RESULT_PLAIN_VIF_TOO_LONG;
  }
  if (pos + text_length > length) {
    return HeaderResult::HEADER_RESULT_TRUNCATED_PLAIN_VIF;
  }
  header->plain_vif_pos = pos;
  header->plain_vif_length = text_length;
  header->length = std::max(header->length, pos + text_length);
  return HeaderResult::HEADER_RESULT_OK;
}

inline bool plain_vif_is_printable(const uint8_t *data, const RecordHeader &header) {
  return std::all_of(data + header.plain_vif_pos, data + header.plain_vif_pos + header.plain_vif_length,
                     [](uint8_t c) { return c >= 0x20 && c <= 0x7E; });
}

// Reads the header of the record at data, which is not a special function. The one place that walks DIFEs and
// VIFEs, so the limits are the same wherever records are read.
inline HeaderResult parse_record_header(const uint8_t *data, size_t length, RecordHeader *header) {
  *header = RecordHeader{};
  if (length == 0) {
    return HeaderResult::HEADER_RESULT_MISSING_VIF;
  }
  size_t pos = 1;
  uint8_t extension = data[0] & 0x80;
  while (extension != 0) {
    if (pos >= length) {
      return HeaderResult::HEADER_RESULT_TRUNCATED_DIFE;
    }
    if (pos - 1 >= MAX_EXTENSIONS) {
      return HeaderResult::HEADER_RESULT_TOO_MANY_DIFES;
    }
    extension = data[pos++] & 0x80;
  }
  header->dife_length = pos - 1;
  if (pos >= length) {
    return HeaderResult::HEADER_RESULT_MISSING_VIF;
  }
  header->vif_pos = pos;
  const uint8_t vif = data[pos++];
  if ((vif & 0x7F) != 0x7C) {
    return parse_vifes(data, length, pos, vif, header);
  }
  // Plain text VIF: a length byte and that many characters. Meters send them in front of the VIFEs (as libmbus
  // reads them); the example of EN 13757-3:2018, Table C.2 has them behind. Text that is not printable tells
  // that the other order is meant.
  RecordHeader text_first = *header;
  HeaderResult text_first_result = parse_plain_vif(data, length, pos, &text_first);
  if (text_first_result == HeaderResult::HEADER_RESULT_OK) {
    text_first_result = parse_vifes(data, length, text_first.length, vif, &text_first);
  }
  // A text without characters is none: a 00h here is the last VIFE of the other order
  if (text_first_result == HeaderResult::HEADER_RESULT_OK && text_first.plain_vif_length != 0 &&
      plain_vif_is_printable(data, text_first)) {
    *header = text_first;
    return HeaderResult::HEADER_RESULT_OK;
  }
  RecordHeader vifes_first = *header;
  HeaderResult vifes_first_result = parse_vifes(data, length, pos, vif, &vifes_first);
  if (vifes_first_result == HeaderResult::HEADER_RESULT_OK) {
    vifes_first_result = parse_plain_vif(data, length, vifes_first.length, &vifes_first);
  }
  if (vifes_first_result == HeaderResult::HEADER_RESULT_OK && plain_vif_is_printable(data, vifes_first)) {
    *header = vifes_first;
    return HeaderResult::HEADER_RESULT_OK;
  }
  if (text_first_result == HeaderResult::HEADER_RESULT_OK) {
    *header = text_first;
  }
  return text_first_result;
}

// Length of the header of the record at data, 0 if it cannot be read
inline size_t record_header_length(const uint8_t *data, size_t length) {
  RecordHeader header;
  return parse_record_header(data, length, &header) == HeaderResult::HEADER_RESULT_OK ? header.length : 0;
}

// Offset of the manufacturer specific data: the byte behind the MDH, which is the first DIF 0Fh or 1Fh
// (EN 13757-3:2018, 6.1). The records in front of it are walked, so a 0Fh inside a record is not taken for it.
// Returns length if there is no MDH or the records cannot be walked.
inline size_t manufacturer_data_offset(const uint8_t *data, size_t length) {
  size_t pos = 0;
  while (pos < length) {
    const uint8_t dif = data[pos];
    if (dif == 0x2F) {
      pos++;
      continue;
    }
    if (dif == 0x0F || dif == 0x1F) {
      return pos + 1;
    }
    // Another special function: the records cannot be walked any further
    if ((dif & 0x0F) == 0x0F) {
      return length;
    }
    const size_t header = record_header_length(data + pos, length - pos);
    if (header == 0) {
      return length;
    }
    pos += header;
    size_t data_length = dif_data_length(dif);
    if ((dif & 0x0F) == 0x0D) {
      if (pos >= length || !variable_data_length(data[pos], &data_length)) {
        return length;
      }
      pos++;
    }
    pos += data_length;
  }
  return length;
}

}  // namespace esphome::mbus::records_codec
