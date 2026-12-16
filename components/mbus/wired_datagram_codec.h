#pragma once

#include "ci_codec.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

// Link layer framing of wired M-Bus (EN 13757-2:2018, 5.7): format class FT1.2 of EN 60870-5-1 with the
// datagram structure of EN 60870-5-2. The optical interface of EN 1434-3:2008 uses the same link layer.
// Header-only and free of ESPHome dependencies.
namespace esphome::mbus::wired_datagram_codec {

// FT1.2 frame delimiters; examples in EN 13757-2:2018, Annex F
static constexpr uint8_t START_SHORT = 0x10;
static constexpr uint8_t START_LONG = 0x68;
static constexpr uint8_t STOP = 0x16;
// Single character acknowledge (EN 13757-2:2018, 5.7.3.1, NOTE)
static constexpr uint8_t ACK = 0xE5;

// Control field. Bit 6 is set in every datagram to a meter and clear in every datagram of a meter.
static constexpr uint8_t CONTROL_DIRECTION_TO_METER = 0x40;
// Frame count bit and frame count valid bit of datagrams to a meter (EN 13757-2:2018, 5.7.7)
static constexpr uint8_t CONTROL_FCB = 0x20;
static constexpr uint8_t CONTROL_FCV = 0x10;
// Access demand and data flow control bits of datagrams of a meter (EN 13757-2:2018, 5.7.3.4)
static constexpr uint8_t CONTROL_ACD = 0x20;
static constexpr uint8_t CONTROL_DFC = 0x10;
// SND_NKE needs FCB and FCV cleared (EN 13757-2:2018, 5.7.3.1, 5.7.7)
static constexpr uint8_t CONTROL_SND_NKE = 0x40;
// REQ_UD2 needs FCV set; FCB is added per request (EN 13757-2:2018, 5.7.3.3, 5.7.7)
static constexpr uint8_t CONTROL_REQ_UD2 = 0x5B;
// SND_UD is 53h, or 73h with FCB (EN 13757-2:2018, 5.7.3.5)
static constexpr uint8_t CONTROL_SND_UD = 0x53;
// SND_UD2 = 0x43 (EN 13757-2:2018, 5.7.3.5): not implemented
static constexpr uint8_t CONTROL_RSP_UD = 0x08;

// Addresses (EN 13757-2:2018, 5.7.5)
static constexpr uint8_t ADDRESS_UNCONFIGURED = 0;
static constexpr uint8_t ADDRESS_PRIMARY_MAX = 250;
static constexpr uint8_t ADDRESS_SELECTED = 253;
static constexpr uint8_t ADDRESS_TEST = 254;
static constexpr uint8_t ADDRESS_BROADCAST = 255;

static constexpr size_t SHORT_DATAGRAM_SIZE = 5;
// Start, L, L, start in front of the user data; checksum and stop behind it
static constexpr size_t LONG_DATAGRAM_OVERHEAD = 6;
// The L field counts C, A and CI plus the data behind them (EN 13757-2:2018, Annex F.2)
static constexpr size_t LONG_DATAGRAM_MIN_L = 3;
static constexpr size_t LONG_DATAGRAM_MAX_DATA = 255 - LONG_DATAGRAM_MIN_L;
static constexpr size_t LONG_DATAGRAM_MAX_SIZE = 255 + LONG_DATAGRAM_OVERHEAD;
static constexpr size_t SELECTION_DATAGRAM_SIZE = 17;

// Arithmetic sum over C, A, CI and data, modulo 256 (FT1.2)
inline uint8_t checksum(const uint8_t *data, size_t length) {
  uint8_t sum = 0;
  for (size_t i = 0; i < length; i++) {
    sum += data[i];
  }
  return sum;
}

inline uint8_t control_with_fcb(uint8_t control, bool fcb) { return fcb ? (control | CONTROL_FCB) : control; }

inline std::array<uint8_t, SHORT_DATAGRAM_SIZE> build_short_datagram(uint8_t control, uint8_t address) {
  return {START_SHORT, control, address, static_cast<uint8_t>(control + address), STOP};
}

// Writes a long datagram to out and returns its size, or 0 if the data does not fit.
inline size_t build_long_datagram(uint8_t control, uint8_t address, uint8_t ci, const uint8_t *data, size_t length,
                                  uint8_t *out, size_t capacity) {
  const size_t size = length + LONG_DATAGRAM_MIN_L + LONG_DATAGRAM_OVERHEAD;
  if (length > LONG_DATAGRAM_MAX_DATA || size > capacity) {
    return 0;
  }
  const uint8_t l_field = static_cast<uint8_t>(length + LONG_DATAGRAM_MIN_L);
  out[0] = START_LONG;
  out[1] = l_field;
  out[2] = l_field;
  out[3] = START_LONG;
  out[4] = control;
  out[5] = address;
  out[6] = ci;
  for (size_t i = 0; i < length; i++) {
    out[7 + i] = data[i];
  }
  out[7 + length] = checksum(out + 4, l_field);
  out[8 + length] = STOP;
  return size;
}

// Sets the FCB of a long datagram written by build_long_datagram() and corrects its checksum
inline void set_long_datagram_fcb(uint8_t *datagram, size_t size, bool fcb) {
  const uint8_t control = fcb ? (datagram[4] | CONTROL_FCB) : (datagram[4] & ~CONTROL_FCB);
  datagram[size - 2] = static_cast<uint8_t>(datagram[size - 2] + control - datagram[4]);
  datagram[4] = control;
}

// Secondary address as sent on the wire: identification number (BCD, LSB first), manufacturer, version, device
// type (EN 13757-7:2018, 7.5.1 to 7.5.4). The 64-bit value is written as 16 hex digits: the identification
// number as printed on the meter, then the remaining four bytes in wire order, e.g. 0x12345678FA120207 is
// ID 12345678, manufacturer bytes FA 12, version 02, type 07.
inline std::array<uint8_t, 8> secondary_address_bytes(uint64_t secondary_address) {
  return {static_cast<uint8_t>(secondary_address >> 32), static_cast<uint8_t>(secondary_address >> 40),
          static_cast<uint8_t>(secondary_address >> 48), static_cast<uint8_t>(secondary_address >> 56),
          static_cast<uint8_t>(secondary_address >> 24), static_cast<uint8_t>(secondary_address >> 16),
          static_cast<uint8_t>(secondary_address >> 8),  static_cast<uint8_t>(secondary_address)};
}

// Compares the address a meter answers with (first eight bytes of the long header) to the configured one, the
// way the meter does on selection (EN 13757-7:2018, 8.4): a nibble Fh in the identification number and a byte
// FFh in manufacturer, version or device type are wildcards (7.5.1 to 7.5.4).
inline bool secondary_address_matches(uint64_t secondary_address, const uint8_t *actual) {
  const std::array<uint8_t, 8> expected = secondary_address_bytes(secondary_address);
  for (size_t i = 0; i < 4; i++) {
    for (uint8_t mask : {uint8_t{0xF0}, uint8_t{0x0F}}) {
      if ((expected[i] & mask) != mask && (expected[i] & mask) != (actual[i] & mask)) {
        return false;
      }
    }
  }
  for (size_t i = 4; i < 8; i++) {
    if (expected[i] != 0xFF && expected[i] != actual[i]) {
      return false;
    }
  }
  return true;
}

// Selection datagram (EN 13757-7:2018, Table 44). The meter ignores the FCB of a selection (8.4), so it is not
// part of the FCB sequence and always goes out with the C field 73h.
inline std::array<uint8_t, SELECTION_DATAGRAM_SIZE> build_selection_datagram(uint64_t secondary_address) {
  const std::array<uint8_t, 8> address = secondary_address_bytes(secondary_address);
  std::array<uint8_t, SELECTION_DATAGRAM_SIZE> datagram{};
  build_long_datagram(control_with_fcb(CONTROL_SND_UD, true), ADDRESS_SELECTED, ci_codec::CI_SELECT, address.data(),
                      address.size(), datagram.data(), datagram.size());
  return datagram;
}

enum class DatagramType : uint8_t {
  DATAGRAM_TYPE_ACK,
  DATAGRAM_TYPE_SHORT,
  DATAGRAM_TYPE_LONG,
};

enum class ParseResult : uint8_t {
  // The bytes so far are the beginning of a datagram; size holds the total datagram size once it is known, else 0
  PARSE_RESULT_INCOMPLETE,
  PARSE_RESULT_DATAGRAM,
  // The bytes are not the beginning of a valid datagram
  PARSE_RESULT_INVALID,
};

struct Datagram {
  DatagramType type{DatagramType::DATAGRAM_TYPE_ACK};
  // Bytes the datagram occupies in the buffer
  size_t size{0};
  // Short and long datagrams
  uint8_t control{0};
  uint8_t address{0};
  // Long datagrams only; data points into the parsed buffer
  uint8_t ci{0};
  const uint8_t *data{nullptr};
  size_t data_length{0};
};

// Parses the datagram that starts at data[0]. Bytes behind a complete datagram are left alone.
inline ParseResult parse_datagram(const uint8_t *data, size_t length, Datagram *datagram) {
  *datagram = Datagram{};
  if (length == 0) {
    return ParseResult::PARSE_RESULT_INCOMPLETE;
  }
  if (data[0] == ACK) {
    datagram->type = DatagramType::DATAGRAM_TYPE_ACK;
    datagram->size = 1;
    return ParseResult::PARSE_RESULT_DATAGRAM;
  }
  if (data[0] == START_SHORT) {
    datagram->type = DatagramType::DATAGRAM_TYPE_SHORT;
    datagram->size = SHORT_DATAGRAM_SIZE;
    if (length < SHORT_DATAGRAM_SIZE) {
      return ParseResult::PARSE_RESULT_INCOMPLETE;
    }
    if (data[3] != static_cast<uint8_t>(data[1] + data[2]) || data[4] != STOP) {
      return ParseResult::PARSE_RESULT_INVALID;
    }
    datagram->control = data[1];
    datagram->address = data[2];
    return ParseResult::PARSE_RESULT_DATAGRAM;
  }
  if (data[0] != START_LONG) {
    return ParseResult::PARSE_RESULT_INVALID;
  }
  datagram->type = DatagramType::DATAGRAM_TYPE_LONG;
  if (length < 2) {
    return ParseResult::PARSE_RESULT_INCOMPLETE;
  }
  const size_t l_field = data[1];
  if (l_field < LONG_DATAGRAM_MIN_L || (length >= 3 && data[2] != data[1]) || (length >= 4 && data[3] != START_LONG)) {
    return ParseResult::PARSE_RESULT_INVALID;
  }
  if (length < 3) {
    return ParseResult::PARSE_RESULT_INCOMPLETE;
  }
  datagram->size = l_field + LONG_DATAGRAM_OVERHEAD;
  if (length < datagram->size) {
    return ParseResult::PARSE_RESULT_INCOMPLETE;
  }
  if (data[datagram->size - 2] != checksum(data + 4, l_field) || data[datagram->size - 1] != STOP) {
    return ParseResult::PARSE_RESULT_INVALID;
  }
  datagram->control = data[4];
  datagram->address = data[5];
  datagram->ci = data[6];
  datagram->data = data + 7;
  datagram->data_length = l_field - LONG_DATAGRAM_MIN_L;
  return ParseResult::PARSE_RESULT_DATAGRAM;
}

// A datagram sent to a meter. Received on the own line it is the echo of what was just sent (level converters
// and optical heads commonly loop the transmit signal back).
inline bool is_datagram_to_meter(const Datagram &datagram) {
  return datagram.type != DatagramType::DATAGRAM_TYPE_ACK && (datagram.control & CONTROL_DIRECTION_TO_METER) != 0;
}

// RSP_UD, whatever its ACD and DFC bits say
inline bool is_rsp_ud(const Datagram &datagram) {
  return datagram.type == DatagramType::DATAGRAM_TYPE_LONG &&
         (datagram.control & static_cast<uint8_t>(~(CONTROL_ACD | CONTROL_DFC))) == CONTROL_RSP_UD;
}

enum class ReceiveResult : uint8_t {
  RECEIVE_RESULT_WAITING,
  RECEIVE_RESULT_DATAGRAM,
  RECEIVE_RESULT_INVALID,
};

// Assembles the answer of a meter from the bytes of the line, however they are chunked. Own datagrams that are
// echoed back are skipped; anything that is not a valid datagram ends the reception as invalid.
class DatagramReceiver {
 public:
  void reset() {
    this->length_ = 0;
    this->echoes_ = 0;
    this->datagram_ = Datagram{};
    this->result_ = ReceiveResult::RECEIVE_RESULT_WAITING;
  }

  // Number of bytes to read next. Never reaches behind the datagram in progress, and is 0 once there is a result.
  size_t wanted() const {
    if (this->result_ != ReceiveResult::RECEIVE_RESULT_WAITING) {
      return 0;
    }
    return this->datagram_.size > this->length_ ? this->datagram_.size - this->length_ : 1;
  }

  // Where the next wanted() bytes go
  uint8_t *tail() { return this->buffer_.data() + this->length_; }

  // Takes over count bytes written to tail(), at most wanted()
  ReceiveResult advance(size_t count) {
    if (count > this->wanted()) {
      this->result_ = ReceiveResult::RECEIVE_RESULT_INVALID;
      return this->result_;
    }
    this->length_ += count;
    switch (parse_datagram(this->buffer_.data(), this->length_, &this->datagram_)) {
      case ParseResult::PARSE_RESULT_INCOMPLETE:
        break;
      case ParseResult::PARSE_RESULT_DATAGRAM:
        if (is_datagram_to_meter(this->datagram_)) {
          this->echoes_++;
          this->length_ = 0;
          this->datagram_ = Datagram{};
        } else {
          this->result_ = ReceiveResult::RECEIVE_RESULT_DATAGRAM;
        }
        break;
      case ParseResult::PARSE_RESULT_INVALID:
        this->result_ = ReceiveResult::RECEIVE_RESULT_INVALID;
        break;
    }
    return this->result_;
  }

  ReceiveResult result() const { return this->result_; }
  // Valid while result() is RECEIVE_RESULT_DATAGRAM; its data points into the buffer of the receiver
  const Datagram &datagram() const { return this->datagram_; }
  // Bytes of the datagram in progress, or of what made the reception invalid
  const uint8_t *data() const { return this->buffer_.data(); }
  size_t size() const { return this->length_; }
  uint8_t echoes() const { return this->echoes_; }

 protected:
  std::array<uint8_t, LONG_DATAGRAM_MAX_SIZE> buffer_{};
  size_t length_{0};
  Datagram datagram_{};
  ReceiveResult result_{ReceiveResult::RECEIVE_RESULT_WAITING};
  uint8_t echoes_{0};
};

}  // namespace esphome::mbus::wired_datagram_codec
