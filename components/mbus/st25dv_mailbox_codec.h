#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace esphome::mbus::st25dv_mailbox_codec {

// The mailbox of an ST25DV tag (fast transfer mode) as an ISO 15693 reader sees it: the requests a reader sends
// and what the answers say. Names and values follow the datasheet of the ST25DV04K/16K/64K (ST, DS10925 Rev 12),
// page numbers refer to it; the ST25DVxxKC (ST, DS13519) differs in its static registers only. A request here is what
// goes to the tag without the CRC; an answer is what the tag sent behind its flag byte.

// Custom commands of the tag (7.6.26 to 7.6.33, p. 110-118)
static constexpr uint8_t COMMAND_READ_CONFIGURATION = 0xA0;
static constexpr uint8_t COMMAND_WRITE_MESSAGE = 0xAA;
static constexpr uint8_t COMMAND_READ_MESSAGE = 0xAC;
static constexpr uint8_t COMMAND_READ_DYNAMIC_CONFIGURATION = 0xAD;
static constexpr uint8_t COMMAND_WRITE_DYNAMIC_CONFIGURATION = 0xAE;
// Every custom command carries the manufacturer code of ST
static constexpr uint8_t IC_MFG_CODE = 0x02;
// Request flags: high data rate, no UID. The tag of a meter is the only one in the field.
static constexpr uint8_t REQUEST_FLAGS = 0x02;

// Static registers, read with Read Configuration (Table 11). ST25DVxxK: MB_MODE in 0Dh, MB_WDG in 0Eh.
// ST25DVxxKC: both in the register 0Dh, and 0Eh is another register that a reader cannot access.
static constexpr uint8_t REGISTER_MB_MODE = 0x0D;
static constexpr uint8_t REGISTER_MB_WDG = 0x0E;
// Dynamic registers, read and written with Read and Write Dynamic Configuration
static constexpr uint8_t REGISTER_EH_CTRL_DYN = 0x02;
static constexpr uint8_t REGISTER_MB_CTRL_DYN = 0x0D;

// MB_MODE: the manufacturer of the device has to allow the mailbox, the tag leaves the factory with 0 (Table 15)
static constexpr uint8_t MB_MODE_AUTHORIZED = 0x01;
static constexpr uint8_t MB_WDG_MASK = 0x07;

// EH_CTRL_Dyn: the tag is supplied by the device it sits in. Without that there is no mailbox (p. 24, 39).
static constexpr uint8_t EH_CTRL_VCC_ON = 0x08;

// MB_CTRL_Dyn (Table 19). "Host" is the device behind the tag, here the meter; "RF" is the reader. Only MB_EN can
// be written.
static constexpr uint8_t MB_CTRL_MB_EN = 0x01;
// A mailbox message of the meter waits for the reader; falls when the reader has read its last byte
static constexpr uint8_t MB_CTRL_HOST_PUT_MSG = 0x02;
// A mailbox message of the reader waits for the meter
static constexpr uint8_t MB_CTRL_RF_PUT_MSG = 0x04;
// The meter did not fetch the mailbox message of the reader within the watchdog time
static constexpr uint8_t MB_CTRL_HOST_MISS_MSG = 0x10;
// The reader did not fetch the mailbox message of the meter within the watchdog time
static constexpr uint8_t MB_CTRL_RF_MISS_MSG = 0x20;
static constexpr uint8_t MB_CTRL_HOST_CURRENT_MSG = 0x40;
static constexpr uint8_t MB_CTRL_RF_CURRENT_MSG = 0x80;

// Enabled and no mailbox message waiting: a mailbox message can be written
inline constexpr bool mailbox_free(uint8_t mb_ctrl) {
  return (mb_ctrl & (MB_CTRL_MB_EN | MB_CTRL_HOST_PUT_MSG | MB_CTRL_RF_PUT_MSG)) == MB_CTRL_MB_EN;
}

// Error codes of the mailbox commands (p. 116-118). "Mailbox busy" and "mailbox off" both are 0Fh, and so is a
// request while the meter talks to the tag (p. 80).
static constexpr uint8_t ERROR_NOT_RECOGNIZED = 0x02;
static constexpr uint8_t ERROR_OPTION_NOT_SUPPORTED = 0x03;
static constexpr uint8_t ERROR_NO_INFORMATION = 0x0F;

// The mailbox holds up to 256 bytes (p. 115)
static constexpr size_t MAX_MAILBOX_MESSAGE_SIZE = 256;
// Flags, command, manufacturer code and length in front of the mailbox message
static constexpr size_t WRITE_MESSAGE_HEAD_SIZE = 4;
static constexpr size_t MAX_WRITE_MESSAGE_SIZE = WRITE_MESSAGE_HEAD_SIZE + MAX_MAILBOX_MESSAGE_SIZE;

static constexpr size_t UID_SIZE = 8;

// Read Configuration: the value of a static register
inline constexpr std::array<uint8_t, 4> read_configuration(uint8_t reg) {
  return {REQUEST_FLAGS, COMMAND_READ_CONFIGURATION, IC_MFG_CODE, reg};
}

// Read Dynamic Configuration: the value of a dynamic register
inline constexpr std::array<uint8_t, 4> read_dynamic_configuration(uint8_t reg) {
  return {REQUEST_FLAGS, COMMAND_READ_DYNAMIC_CONFIGURATION, IC_MFG_CODE, reg};
}

// Write Dynamic Configuration
inline constexpr std::array<uint8_t, 5> write_dynamic_configuration(uint8_t reg, uint8_t value) {
  return {REQUEST_FLAGS, COMMAND_WRITE_DYNAMIC_CONFIGURATION, IC_MFG_CODE, reg, value};
}

// Write Message: writes the request with the mailbox message to out and returns its size, 0 if the mailbox
// message is empty or does not fit into the mailbox or into out. The length is sent as the number of bytes
// minus 1.
inline constexpr size_t write_message(std::span<const uint8_t> mailbox_message, std::span<uint8_t> out) {
  const size_t size = WRITE_MESSAGE_HEAD_SIZE + mailbox_message.size();
  if (mailbox_message.empty() || mailbox_message.size() > MAX_MAILBOX_MESSAGE_SIZE || out.size() < size) {
    return 0;
  }
  out[0] = REQUEST_FLAGS;
  out[1] = COMMAND_WRITE_MESSAGE;
  out[2] = IC_MFG_CODE;
  out[3] = static_cast<uint8_t>(mailbox_message.size() - 1);
  for (size_t i = 0; i < mailbox_message.size(); i++) {
    out[WRITE_MESSAGE_HEAD_SIZE + i] = mailbox_message[i];
  }
  return size;
}

// Read Message from the first byte with the number of bytes 0: the whole mailbox message (p. 117)
inline constexpr std::array<uint8_t, 5> read_message() {
  return {REQUEST_FLAGS, COMMAND_READ_MESSAGE, IC_MFG_CODE, 0x00, 0x00};
}

// The value in the answer to Read Configuration or Read Dynamic Configuration; false if the answer is not one
// byte
inline constexpr bool register_value(std::span<const uint8_t> answer, uint8_t &value) {
  if (answer.size() != 1) {
    return false;
  }
  value = answer[0];
  return true;
}

// What the static registers say about the mailbox
struct MailboxConfiguration {
  // MB_MODE: the mailbox can be enabled at all
  bool authorized{false};
  // MB_WDG, 0 to 7
  uint8_t watchdog{0};
};

// ST25DVxxK: registers 0Dh and 0Eh
inline constexpr MailboxConfiguration configuration_k(uint8_t mb_mode, uint8_t mb_wdg) {
  return {(mb_mode & MB_MODE_AUTHORIZED) != 0, static_cast<uint8_t>(mb_wdg & MB_WDG_MASK)};
}

// ST25DVxxKC: register 0Dh holds MB_MODE in bit 0 and MB_WDG in bits 3 to 1
inline constexpr MailboxConfiguration configuration_kc(uint8_t ftm) {
  return {(ftm & MB_MODE_AUTHORIZED) != 0, static_cast<uint8_t>((ftm >> 1) & MB_WDG_MASK)};
}

// Watchdog time of the mailbox for a value of MB_WDG in ms; 0 for no limit. After it the tag sets a miss flag
// and lets the other side write again (Table 17).
inline constexpr uint32_t watchdog_ms(uint8_t mb_wdg) {
  const uint8_t code = mb_wdg & MB_WDG_MASK;
  return code == 0 ? 0 : uint32_t(30) << (code - 1);
}

// What the UID of a tag says, most significant byte first: E0h, the manufacturer code and the product code
// (p. 61, 133)
enum class Product : uint8_t {
  PRODUCT_NOT_ST,    // not a tag of ST
  PRODUCT_OTHER,     // a tag of ST that is no ST25DV known here
  PRODUCT_ST25DV,    // ST25DV04K, ST25DV16K and ST25DV64K
  PRODUCT_ST25DV_KC  // ST25DV04KC, ST25DV16KC and ST25DV64KC
};

inline constexpr Product product(std::span<const uint8_t, UID_SIZE> uid) {
  if (uid[0] != 0xE0 || uid[1] != IC_MFG_CODE) {
    return Product::PRODUCT_NOT_ST;
  }
  switch (uid[2]) {
    // The 4K and the 16K/64K devices, each with open drain and with CMOS output
    case 0x24:
    case 0x25:
    case 0x26:
    case 0x27:
      return Product::PRODUCT_ST25DV;
    case 0x50:
    case 0x51:
    case 0x52:
    case 0x53:
      return Product::PRODUCT_ST25DV_KC;
    default:
      return Product::PRODUCT_OTHER;
  }
}

}  // namespace esphome::mbus::st25dv_mailbox_codec
