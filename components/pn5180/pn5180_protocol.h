#pragma once

// Host interface of the PN5180 and the ISO 15693 and ISO 14443 A requests the component sends, without any ESPHome
// dependency. Datasheet: NXP PN5180A0XX-C1/C2, Rev. 3.6.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace esphome::pn5180::protocol {

// Host interface instructions; every one is sent in one SPI frame
static constexpr uint8_t INSTRUCTION_WRITE_REGISTER = 0x00;
static constexpr uint8_t INSTRUCTION_WRITE_REGISTER_OR_MASK = 0x01;
static constexpr uint8_t INSTRUCTION_WRITE_REGISTER_AND_MASK = 0x02;
static constexpr uint8_t INSTRUCTION_READ_REGISTER = 0x04;
static constexpr uint8_t INSTRUCTION_READ_EEPROM = 0x07;
static constexpr uint8_t INSTRUCTION_SEND_DATA = 0x09;
static constexpr uint8_t INSTRUCTION_READ_DATA = 0x0A;
static constexpr uint8_t INSTRUCTION_LOAD_RF_CONFIG = 0x11;
static constexpr uint8_t INSTRUCTION_RF_ON = 0x16;
static constexpr uint8_t INSTRUCTION_RF_OFF = 0x17;

// Registers
static constexpr uint8_t REGISTER_SYSTEM_CONFIG = 0x00;
static constexpr uint8_t REGISTER_IRQ_ENABLE = 0x01;
static constexpr uint8_t REGISTER_IRQ_STATUS = 0x02;
static constexpr uint8_t REGISTER_IRQ_CLEAR = 0x03;
static constexpr uint8_t REGISTER_CRC_RX_CONFIG = 0x12;
static constexpr uint8_t REGISTER_RX_STATUS = 0x13;
static constexpr uint8_t REGISTER_CRC_TX_CONFIG = 0x19;
static constexpr uint8_t REGISTER_SIGPRO_RM_CONFIG = 0x1C;
static constexpr uint8_t REGISTER_RF_STATUS = 0x1D;
static constexpr uint8_t REGISTER_RF_CONTROL_RX = 0x22;
// Receiver: gain of the baseband amplifier in RF_CONTROL_RX, threshold of the subcarrier detector in SIGPRO_RM_CONFIG
static constexpr uint32_t RF_CONTROL_RX_GAIN_MASK = 0x03;
static constexpr uint8_t SIGPRO_RM_CONFIG_MIN_LEVEL_SHIFT = 12;
static constexpr uint32_t SIGPRO_RM_CONFIG_MIN_LEVEL_MASK = 0x0FUL << SIGPRO_RM_CONFIG_MIN_LEVEL_SHIFT;
// Gain in dB for the values of the gain field
static constexpr uint8_t RX_GAINS_DB[] = {33, 40, 50, 57};
// Value of a receiver option that leaves the setting as the chip loads it
static constexpr uint8_t RECEIVER_AS_LOADED = 0xFF;

// EEPROM: product, firmware and EEPROM version, two bytes each, minor version first
static constexpr uint8_t EEPROM_VERSIONS = 0x10;
static constexpr uint8_t EEPROM_VERSIONS_SIZE = 6;
// EEPROM: one byte, bit 0 set if the IRQ pin is active high
static constexpr uint8_t EEPROM_IRQ_PIN_CONFIG = 0x1A;
static constexpr uint8_t IRQ_PIN_ACTIVE_HIGH = 0x01;

// CRC_RX_CONFIG and CRC_TX_CONFIG bit 0: the chip checks or appends the CRC
static constexpr uint32_t CRC_CONFIG_ENABLE = 0x00000001;

// SYSTEM_CONFIG bits 2:0 select the transceive command
static constexpr uint32_t SYSTEM_CONFIG_COMMAND_MASK = 0x00000007;
static constexpr uint32_t SYSTEM_CONFIG_COMMAND_TRANSCEIVE = 0x00000003;

// IRQ_STATUS and IRQ_CLEAR bits
static constexpr uint32_t IRQ_RX = 1UL << 0;
static constexpr uint32_t IRQ_TX = 1UL << 1;
static constexpr uint32_t IRQ_TX_RFON = 1UL << 9;
static constexpr uint32_t IRQ_RF_ACTIVE_ERROR = 1UL << 10;
static constexpr uint32_t IRQ_RX_SOF_DET = 1UL << 14;
static constexpr uint32_t IRQ_TEMPSENS_ERROR = 1UL << 16;
static constexpr uint32_t IRQ_GENERAL_ERROR = 1UL << 17;
static constexpr uint32_t IRQ_ALL = 0x000FFFFF;
// What IRQ_ENABLE puts on the IRQ pin: the flags the component waits for. IRQ_GENERAL_ERROR has no enable bit.
static constexpr uint32_t IRQ_ENABLED =
    IRQ_RX | IRQ_TX | IRQ_TX_RFON | IRQ_RF_ACTIVE_ERROR | IRQ_RX_SOF_DET | IRQ_TEMPSENS_ERROR;

// RX_STATUS: received bytes in bits 8:0, then integrity (CRC or parity), protocol and collision errors
static constexpr uint32_t RX_STATUS_LENGTH_MASK = 0x000001FF;
static constexpr uint32_t RX_STATUS_LAST_BITS_SHIFT = 13;
static constexpr uint32_t RX_STATUS_LAST_BITS_MASK = 7UL << RX_STATUS_LAST_BITS_SHIFT;
static constexpr uint32_t RX_STATUS_INTEGRITY_ERROR = 1UL << 16;
static constexpr uint32_t RX_STATUS_ERRORS = RX_STATUS_INTEGRITY_ERROR | (1UL << 17) | (1UL << 18);
static constexpr uint32_t ISO14443A_NAK_BITS = 4;

// RF_STATUS bits 26:24: state of the transceive command
static constexpr uint8_t TRANSCEIVE_STATE_WAIT_TRANSMIT = 1;

// LOAD_RF_CONFIG for ISO 15693: ASK 100 % at 26 kbit/s to the tag, 26 kbit/s back
static constexpr uint8_t RF_CONFIG_ISO15693_TX = 0x0D;
static constexpr uint8_t RF_CONFIG_ISO15693_RX = 0x8D;

// LOAD_RF_CONFIG for ISO 14443 A at 106 kbit/s
static constexpr uint8_t RF_CONFIG_ISO14443A_TX = 0x00;
static constexpr uint8_t RF_CONFIG_ISO14443A_RX = 0x80;

// Largest SEND_DATA payload and READ_DATA answer of the chip
static constexpr size_t MAX_REQUEST_SIZE = 260;
static constexpr size_t MAX_RESPONSE_SIZE = 508;

// ISO 15693 Inventory in one slot, at the high data rate, without a mask
static constexpr std::array<uint8_t, 3> ISO15693_INVENTORY = {0x26, 0x01, 0x00};
// The first byte of every ISO 15693 answer holds the response flags; bit 0 set means the next byte is an error code
static constexpr uint8_t ISO15693_RESPONSE_FLAG_ERROR = 0x01;
// Error code "no information given"
static constexpr uint8_t ISO15693_ERROR_NO_INFORMATION = 0x0F;
static constexpr size_t ISO15693_UID_SIZE = 8;

// Request flags: high data rate, and the request names one tag by its UID
static constexpr uint8_t ISO15693_FLAG_HIGH_RATE = 0x02;
static constexpr uint8_t ISO15693_FLAG_ADDRESSED = 0x20;
static constexpr uint8_t ISO15693_COMMAND_READ_SINGLE_BLOCK = 0x20;
// Read Single Block takes a one-byte block number
static constexpr uint8_t ISO15693_LAST_BLOCK = 0xFF;

// ISO 14443 A: REQA is a short frame of 7 bits, answered with the two bytes of ATQA
static constexpr uint8_t ISO14443A_REQA = 0x26;
static constexpr uint8_t ISO14443A_REQA_BITS = 7;
static constexpr size_t ISO14443A_ATQA_SIZE = 2;
// The UID has 4, 7 or 10 bytes and is fetched in up to three cascade levels of 4 bytes with a check byte each
static constexpr size_t ISO14443A_MAX_UID_SIZE = 10;
static constexpr uint8_t ISO14443A_CASCADE_LEVELS = 3;
static constexpr std::array<uint8_t, ISO14443A_CASCADE_LEVELS> ISO14443A_SELECT = {0x93, 0x95, 0x97};
static constexpr size_t ISO14443A_LEVEL_SIZE = 5;
// Number of valid bits: only the command (anticollision), or the command with the whole part of the UID (select)
static constexpr uint8_t ISO14443A_NVB_ANTICOLLISION = 0x20;
static constexpr uint8_t ISO14443A_NVB_SELECT = 0x70;
// First byte of a level whose UID goes on in the next one
static constexpr uint8_t ISO14443A_CASCADE_TAG = 0x88;
// SAK, the answer to a select: the UID is not complete; and the value of a Type 2 tag (MIFARE Ultralight, NTAG)
static constexpr uint8_t ISO14443A_SAK_CASCADE = 0x04;
static constexpr uint8_t ISO14443A_SAK_TYPE2 = 0x00;
// Type 2 tag: READ answers with 4 pages of 4 bytes from the given page on
static constexpr uint8_t TYPE2_COMMAND_READ = 0x30;
static constexpr uint8_t TYPE2_READ_PAGES = 4;
static constexpr size_t TYPE2_READ_SIZE = 16;
static constexpr size_t TYPE2_PAGE_SIZE = 4;
// The capability container is page 3: E1h, version, size of the area in units of 8 bytes, access (the high nibble
// is 0 if everybody may read). The area starts with page 4.
static constexpr size_t TYPE2_CC_OFFSET = 12;
static constexpr uint8_t TYPE2_MAGIC = 0xE1;
static constexpr uint8_t TYPE2_READ_ACCESS_MASK = 0xF0;

// The memory of an NFC Forum tag: a capability container, then TLV structures
static constexpr uint8_t TYPE5_MAGIC_ONE_BYTE_ADDRESS = 0xE1;
static constexpr uint8_t TYPE5_MAGIC_TWO_BYTE_ADDRESS = 0xE2;
// Byte 1 of the capability container, bits 3:2: 00b if everybody may read
static constexpr uint8_t TYPE5_READ_ACCESS_MASK = 0x0C;
static constexpr uint8_t TLV_NULL = 0x00;
static constexpr uint8_t TLV_NDEF = 0x03;
static constexpr uint8_t TLV_TERMINATOR = 0xFE;
// A length byte of FFh is followed by the length in two bytes
static constexpr uint8_t TLV_LONG_LENGTH = 0xFF;
// Longest NDEF message that is read: what the largest common Type 2 tag (NTAG216) holds. With 4 bytes in a block
// this is 223 requests.
static constexpr size_t MAX_NDEF_SIZE = 888;

inline constexpr std::array<uint8_t, 6> write_register(uint8_t instruction, uint8_t reg, uint32_t value) {
  // Register values go out least significant byte first
  return {instruction,
          reg,
          static_cast<uint8_t>(value),
          static_cast<uint8_t>(value >> 8),
          static_cast<uint8_t>(value >> 16),
          static_cast<uint8_t>(value >> 24)};
}

inline constexpr std::array<uint8_t, 2> read_register(uint8_t reg) { return {INSTRUCTION_READ_REGISTER, reg}; }

inline constexpr uint32_t register_value(std::span<const uint8_t, 4> data) {
  return static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
}

inline constexpr uint16_t rx_length(uint32_t rx_status) { return rx_status & RX_STATUS_LENGTH_MASK; }
inline constexpr bool rx_failed(uint32_t rx_status) { return (rx_status & RX_STATUS_ERRORS) != 0; }
// The NAK of an ISO 14443 A tag has 4 bits and no CRC. With the receive CRC on the chip reports it as no byte, 4
// bits behind the last byte (bits 15:13) and an integrity error (measured with an NTAG216, firmware 4.0:
// 00018000h; without the receive CRC 00008001h, with the NAK code as the byte).
inline constexpr bool rx_is_nak(uint32_t rx_status) {
  return (rx_status & (RX_STATUS_LENGTH_MASK | RX_STATUS_LAST_BITS_MASK | RX_STATUS_ERRORS)) ==
         ((ISO14443A_NAK_BITS << RX_STATUS_LAST_BITS_SHIFT) | RX_STATUS_INTEGRITY_ERROR);
}
inline constexpr uint8_t transceive_state(uint32_t rf_status) { return (rf_status >> 24) & 0x07; }

// True if all version bytes are 00h or all FFh: nothing answers on the bus
inline constexpr bool versions_missing(std::span<const uint8_t, EEPROM_VERSIONS_SIZE> versions) {
  bool all_zero = true;
  bool all_ones = true;
  for (uint8_t byte : versions) {
    all_zero = all_zero && byte == 0x00;
    all_ones = all_ones && byte == 0xFF;
  }
  return all_zero || all_ones;
}

// The UID from the answer to an Inventory after its flag byte (DSFID, then the UID least significant byte first),
// written most significant byte first as tags and phones show it. False if the answer has the wrong size.
inline constexpr bool inventory_uid(std::span<const uint8_t> answer, std::span<uint8_t, ISO15693_UID_SIZE> uid) {
  if (answer.size() != 1 + ISO15693_UID_SIZE) {
    return false;
  }
  for (size_t i = 0; i < ISO15693_UID_SIZE; i++) {
    uid[i] = answer[ISO15693_UID_SIZE - i];
  }
  return true;
}

// Read Single Block for the tag with the UID (given most significant byte first, sent least significant byte first)
inline constexpr std::array<uint8_t, 3 + ISO15693_UID_SIZE> read_single_block_request(
    std::span<const uint8_t, ISO15693_UID_SIZE> uid, uint8_t block) {
  std::array<uint8_t, 3 + ISO15693_UID_SIZE> request{ISO15693_FLAG_HIGH_RATE | ISO15693_FLAG_ADDRESSED,
                                                     ISO15693_COMMAND_READ_SINGLE_BLOCK};
  for (size_t i = 0; i < ISO15693_UID_SIZE; i++) {
    request[2 + i] = uid[ISO15693_UID_SIZE - 1 - i];
  }
  request.back() = block;
  return request;
}

inline constexpr std::array<uint8_t, 2> anticollision_request(uint8_t level) {
  return {ISO14443A_SELECT[level], ISO14443A_NVB_ANTICOLLISION};
}

// The check byte of a level is the XOR of its four bytes
inline constexpr bool level_valid(std::span<const uint8_t> part) {
  return part.size() == ISO14443A_LEVEL_SIZE && (part[0] ^ part[1] ^ part[2] ^ part[3]) == part[4];
}

// Select with the part of the UID the anticollision of this level returned, check byte included
inline constexpr std::array<uint8_t, 2 + ISO14443A_LEVEL_SIZE> select_request(
    uint8_t level, std::span<const uint8_t, ISO14443A_LEVEL_SIZE> part) {
  std::array<uint8_t, 2 + ISO14443A_LEVEL_SIZE> request{ISO14443A_SELECT[level], ISO14443A_NVB_SELECT};
  for (size_t i = 0; i < ISO14443A_LEVEL_SIZE; i++) {
    request[2 + i] = part[i];
  }
  return request;
}

// Appends the UID bytes of a level to uid, which holds size bytes so far, and returns the new size; 0 if the level
// does not fit: a UID that goes on starts its level with the cascade tag, a complete one does not, and no UID has
// more than 10 bytes. The caller counts the levels.
inline constexpr size_t append_level(std::span<const uint8_t, ISO14443A_LEVEL_SIZE> part, bool goes_on,
                                     std::span<uint8_t, ISO14443A_MAX_UID_SIZE> uid, size_t size) {
  if (goes_on != (part[0] == ISO14443A_CASCADE_TAG)) {
    return 0;
  }
  const size_t first = goes_on ? 1 : 0;
  if (size + 4 - first > ISO14443A_MAX_UID_SIZE) {
    return 0;
  }
  for (size_t i = first; i < 4; i++) {
    uid[size++] = part[i];
  }
  return size;
}

inline constexpr std::array<uint8_t, 2> read_pages_request(uint8_t page) { return {TYPE2_COMMAND_READ, page}; }

// Where the capability container lies and how it is built
enum class NdefLayout : uint8_t {
  NDEF_LAYOUT_TYPE5,
  NDEF_LAYOUT_TYPE2,
};

enum class NdefResult : uint8_t {
  NDEF_RESULT_NEED_MORE,      // The next block is needed
  NDEF_RESULT_NEED_BUFFER,    // An NDEF message starts: resume() with a buffer of message_size() bytes
  NDEF_RESULT_MESSAGE,        // message() holds the NDEF message
  NDEF_RESULT_NO_MESSAGE,     // A formatted tag without an NDEF message, or one that not everybody may read
  NDEF_RESULT_NOT_FORMATTED,  // No capability container
  NDEF_RESULT_TOO_LONG,       // The NDEF message is longer than MAX_NDEF_SIZE; message_size() holds its length
};

// Finds the NDEF message in the memory of a Type 5 or Type 2 tag, which is fed block by block from its start on.
// The size of a block does not matter.
class NdefParser {
 public:
  constexpr void reset(NdefLayout layout = NdefLayout::NDEF_LAYOUT_TYPE5) {
    this->layout_ = layout;
    this->skip_ = layout == NdefLayout::NDEF_LAYOUT_TYPE2 ? TYPE2_CC_OFFSET : 0;
    this->phase_ = Phase::PHASE_CC;
    this->count_ = 0;
    this->consumed_ = 0;
    this->area_left_ = 0;
    this->size_ = 0;
    this->formatted_ = false;
    this->buffer_ = nullptr;
    this->pending_ = {};
  }

  constexpr NdefResult feed(std::span<const uint8_t> block) {
    for (size_t i = 0; i < block.size(); i++) {
      const NdefResult result = this->byte_(block[i]);
      if (result == NdefResult::NDEF_RESULT_NEED_BUFFER) {
        this->pending_ = block.subspan(i + 1);
      }
      if (result != NdefResult::NDEF_RESULT_NEED_MORE) {
        return result;
      }
    }
    return NdefResult::NDEF_RESULT_NEED_MORE;
  }

  // Goes on behind NDEF_RESULT_NEED_BUFFER with the rest of the block that was fed, which has to be there still.
  // The buffer has to stay until the next reset().
  constexpr NdefResult resume(std::span<uint8_t> buffer) {
    if (buffer.size() < this->length_) {
      return NdefResult::NDEF_RESULT_TOO_LONG;
    }
    this->buffer_ = buffer.data();
    const std::span<const uint8_t> rest = this->pending_;
    this->pending_ = {};
    return this->feed(rest);
  }

  // True once a capability container was read
  constexpr bool formatted() const { return this->formatted_; }
  constexpr uint16_t message_size() const { return this->length_; }
  // Number of bytes of the memory read so far, up to and including the one that gave the last result
  constexpr uint32_t consumed() const { return this->consumed_; }
  constexpr std::span<const uint8_t> message() const { return {this->buffer_, this->size_}; }

 protected:
  enum class Phase : uint8_t {
    PHASE_CC,
    PHASE_TLV_TYPE,
    PHASE_TLV_LENGTH,
    PHASE_TLV_LENGTH_HIGH,
    PHASE_TLV_LENGTH_LOW,
    PHASE_TLV_VALUE,
  };

  constexpr NdefResult byte_(uint8_t byte) {
    this->consumed_++;
    if (this->phase_ == Phase::PHASE_CC) {
      if (this->skip_ != 0) {
        this->skip_--;
        return NdefResult::NDEF_RESULT_NEED_MORE;
      }
      return this->layout_ == NdefLayout::NDEF_LAYOUT_TYPE2 ? this->type2_cc_byte_(byte) : this->cc_byte_(byte);
    }
    // The TLV structures lie in the area the capability container gives the size of
    if (this->area_left_ == 0) {
      return NdefResult::NDEF_RESULT_NO_MESSAGE;
    }
    this->area_left_--;
    const NdefResult result = this->tlv_byte_(byte);
    // Nothing is left to read behind the last byte of the area
    return result == NdefResult::NDEF_RESULT_NEED_MORE && this->area_left_ == 0 ? NdefResult::NDEF_RESULT_NO_MESSAGE
                                                                                : result;
  }

  constexpr NdefResult tlv_byte_(uint8_t byte) {
    switch (this->phase_) {
      case Phase::PHASE_TLV_TYPE:
        if (byte == TLV_TERMINATOR) {
          return NdefResult::NDEF_RESULT_NO_MESSAGE;
        }
        if (byte != TLV_NULL) {
          this->tlv_type_ = byte;
          this->phase_ = Phase::PHASE_TLV_LENGTH;
        }
        break;
      case Phase::PHASE_TLV_LENGTH:
        if (byte == TLV_LONG_LENGTH) {
          this->phase_ = Phase::PHASE_TLV_LENGTH_HIGH;
          break;
        }
        this->length_ = byte;
        return this->value_starts_();
      case Phase::PHASE_TLV_LENGTH_HIGH:
        this->length_ = static_cast<uint16_t>(byte) << 8;
        this->phase_ = Phase::PHASE_TLV_LENGTH_LOW;
        break;
      case Phase::PHASE_TLV_LENGTH_LOW:
        this->length_ |= byte;
        return this->value_starts_();
      case Phase::PHASE_TLV_VALUE:
        if (this->tlv_type_ == TLV_NDEF) {
          this->buffer_[this->size_++] = byte;
        }
        if (++this->count_ == this->length_) {
          if (this->tlv_type_ == TLV_NDEF) {
            return NdefResult::NDEF_RESULT_MESSAGE;
          }
          this->phase_ = Phase::PHASE_TLV_TYPE;
        }
        break;
      case Phase::PHASE_CC:
        break;
    }
    return NdefResult::NDEF_RESULT_NEED_MORE;
  }

  constexpr NdefResult type2_cc_byte_(uint8_t byte) {
    this->cc_[this->count_++] = byte;
    if (this->count_ == 1 && byte != TYPE2_MAGIC) {
      return NdefResult::NDEF_RESULT_NOT_FORMATTED;
    }
    if (this->count_ == 4) {
      this->formatted_ = true;
      if ((byte & TYPE2_READ_ACCESS_MASK) != 0) {
        return NdefResult::NDEF_RESULT_NO_MESSAGE;
      }
      this->area_left_ = static_cast<uint32_t>(this->cc_[2]) * 8;
      this->phase_ = Phase::PHASE_TLV_TYPE;
      return this->area_starts_();
    }
    return NdefResult::NDEF_RESULT_NEED_MORE;
  }

  // An area of no bytes holds no message: nothing is read behind the capability container
  constexpr NdefResult area_starts_() const {
    return this->area_left_ == 0 ? NdefResult::NDEF_RESULT_NO_MESSAGE : NdefResult::NDEF_RESULT_NEED_MORE;
  }

  // Type 5: the capability container has 4 bytes with the size of the area in byte 2, in units of 8 bytes. If that
  // is 0 it has 8 bytes with the size in bytes 6 and 7.
  constexpr NdefResult cc_byte_(uint8_t byte) {
    this->cc_[this->count_++] = byte;
    if (this->count_ == 1 && byte != TYPE5_MAGIC_ONE_BYTE_ADDRESS && byte != TYPE5_MAGIC_TWO_BYTE_ADDRESS) {
      return NdefResult::NDEF_RESULT_NOT_FORMATTED;
    }
    if (this->count_ == 2) {
      this->formatted_ = true;
      if ((byte & TYPE5_READ_ACCESS_MASK) != 0) {
        return NdefResult::NDEF_RESULT_NO_MESSAGE;
      }
    }
    if (this->count_ == 4 && this->cc_[2] != 0) {
      this->area_left_ = static_cast<uint32_t>(this->cc_[2]) * 8;
      this->phase_ = Phase::PHASE_TLV_TYPE;
    }
    if (this->count_ == 8) {
      this->area_left_ = ((static_cast<uint32_t>(this->cc_[6]) << 8) | this->cc_[7]) * 8;
      this->phase_ = Phase::PHASE_TLV_TYPE;
      return this->area_starts_();
    }
    return NdefResult::NDEF_RESULT_NEED_MORE;
  }

  constexpr NdefResult value_starts_() {
    const bool ndef = this->tlv_type_ == TLV_NDEF;
    // A value that does not fit into what is left of the area is none
    if (this->length_ > this->area_left_) {
      return NdefResult::NDEF_RESULT_NO_MESSAGE;
    }
    if (ndef && this->length_ > MAX_NDEF_SIZE) {
      return NdefResult::NDEF_RESULT_TOO_LONG;
    }
    if (this->length_ == 0) {
      // An empty NDEF message is none; other empty structures are skipped
      this->phase_ = Phase::PHASE_TLV_TYPE;
      return ndef ? NdefResult::NDEF_RESULT_NO_MESSAGE : NdefResult::NDEF_RESULT_NEED_MORE;
    }
    this->count_ = 0;
    this->size_ = 0;
    this->phase_ = Phase::PHASE_TLV_VALUE;
    return ndef ? NdefResult::NDEF_RESULT_NEED_BUFFER : NdefResult::NDEF_RESULT_NEED_MORE;
  }

  // Where the message goes, and what was left of the block when it started
  uint8_t *buffer_{nullptr};
  std::span<const uint8_t> pending_{};
  std::array<uint8_t, 8> cc_{};
  // Bytes left in the area behind the capability container
  uint32_t area_left_{0};
  uint32_t consumed_{0};
  // Bytes of the capability container or of the value read so far
  uint16_t count_{0};
  uint16_t length_{0};
  uint16_t size_{0};
  Phase phase_{Phase::PHASE_CC};
  uint8_t tlv_type_{0};
  uint8_t skip_{0};
  NdefLayout layout_{NdefLayout::NDEF_LAYOUT_TYPE5};
  bool formatted_{false};
};

}  // namespace esphome::pn5180::protocol
