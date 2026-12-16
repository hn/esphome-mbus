#pragma once

#include "esphome/components/nfc/nfc.h"
#include "esphome/components/nfc/nfc_tag.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#include "pn5180_protocol.h"

#include <array>
#include <optional>
#include <span>
#include <string>

namespace esphome::pn5180 {

enum class PN5180Result : uint8_t {
  PN5180_RESULT_PENDING,      // Field or request still running
  PN5180_RESULT_OK,           // Field on, or an answer without the error flag is in response()
  PN5180_RESULT_NO_RESPONSE,  // No tag answered
  PN5180_RESULT_RX_ERROR,     // CRC, protocol or collision error, an answer longer than the buffer or cut short
  PN5180_RESULT_TAG_ERROR,    // The tag set the error flag; tag_error_code() holds its code (0 for a Type 2 NAK)
  PN5180_RESULT_FIELD_ERROR,  // Field not switched on (another field nearby) or switched off by overheating
  PN5180_RESULT_FAILED,       // The chip stopped answering or reported an error; it was reset, the session is over
};

enum class PN5180State : uint8_t {
  PN5180_STATE_IDLE,         // Field off
  PN5180_STATE_WAIT_RF_ON,   // Field switched on, waiting for TX_RFON
  PN5180_STATE_FIELD_GUARD,  // Field up, a tag in it still starting
  PN5180_STATE_FIELD_READY,  // Field up, no request running
  PN5180_STATE_WAIT_TX_IRQ,  // Request sent, waiting until it is out
  PN5180_STATE_WAIT_RX_SOF,  // Waiting for the start of the answer
  PN5180_STATE_WAIT_RX_IRQ,  // Answer started, waiting for its end
};

// What the tag search is doing
enum class PN5180ScanStep : uint8_t {
  PN5180_SCAN_STEP_NONE,
  // ISO 15693
  PN5180_SCAN_STEP_INVENTORY,
  // ISO 14443 A, after no ISO 15693 tag answered: REQA, then anticollision and select for each cascade level
  PN5180_SCAN_STEP_REQA,
  PN5180_SCAN_STEP_ANTICOLLISION,
  PN5180_SCAN_STEP_SELECT,
  // A new tag was found and its memory is read for an NDEF message
  PN5180_SCAN_STEP_READ_NDEF,
};

// Reader for ISO 15693 and ISO 14443 A tags. A tag search runs every update_interval when nobody holds a session,
// first for an ISO 15693 tag, then for an ISO 14443 A one; a tag that is new is read for an NDEF message (NFC Forum
// Type 5 or Type 2) before it is reported. Another component can take a session, which switches the field on for
// ISO 15693, and send its own requests; it polls result() from its loop().
class PN5180 : public PollingComponent, public nfc::Nfcc {
 public:
  void set_reset_pin(GPIOPin *reset_pin) { this->reset_pin_ = reset_pin; }
  void set_irq_pin(InternalGPIOPin *irq_pin) { this->irq_pin_ = irq_pin; }
#ifdef USE_PN5180_RECEIVER_OPTIONS
  // Receiver settings in place of those the chip loads, for both protocols: the gain as the value of the register
  // field (0 to 3), the minimum level 0 to 15
  void set_rx_gain(uint8_t gain) { this->rx_gain_ = gain; }
  void set_rx_min_level(uint8_t level) { this->rx_min_level_ = level; }
#endif

  void setup() override;
  void dump_config() override;
  void update() override;
  void loop() override;
  void on_powerdown() override;

#ifdef PN5180_ON_TAG_COUNT
  void add_on_tag_automation(Automation<std::string, const nfc::NfcTag &> *automation) {
    this->tag_automations_.add(automation);
  }
#endif
#ifdef PN5180_ON_TAG_REMOVED_COUNT
  void add_on_tag_removed_automation(Automation<std::string, const nfc::NfcTag &> *automation) {
    this->tag_removed_automations_.add(automation);
  }
#endif

  // Switches the field on; result() is PENDING until it is up, then OK or an error. False if a tag search or
  // another session is running.
  bool begin_session();
  // The field is on or coming up, for a session or for a tag search
  bool session_active() const { return this->state_ != PN5180State::PN5180_STATE_IDLE; }
  // Changes with every session that begins. A holder that reads another value than right after its
  // begin_session(), or finds no session active, has lost its session: the reader ended it after a failure, and
  // another holder may have begun the next one.
  uint8_t session_id() const { return this->session_id_; }
  // Switches the field off. Only the holder of the session calls it.
  void end_session();
  // Sends a whole ISO 15693 request (flags, command, parameters) once the field is up and no request is running
  bool transceive(std::span<const uint8_t> request);
  PN5180Result result() const { return this->result_; }
  // False if the request of the last transceive() provably did not go out: the reader failed before it was handed
  // to the chip for sending
  bool request_sent() const { return this->request_sent_; }
  // The answer after its flag byte; valid until the next transceive()
  std::span<const uint8_t> response() const {
    if (this->response_length_ == 0) {
      return {};
    }
    return std::span<const uint8_t>(this->response_.data() + 1, this->response_length_ - 1);
  }
  uint8_t tag_error_code() const { return this->tag_error_code_; }

 protected:
  // The two transfers of the host interface, each one frame: an instruction with its data to the chip, and the
  // answer of the instruction before. False if the chip did not take the frame.
  virtual bool write_frame(std::span<const uint8_t> head, std::span<const uint8_t> data) = 0;
  virtual bool read_frame(std::span<uint8_t> data) = 0;
  // A frame that is the instruction alone
  bool write_frame_(std::span<const uint8_t> frame) { return this->write_frame(frame, {}); }
  bool write_register_(uint8_t instruction, uint8_t reg, uint32_t value);
  bool read_register_(uint8_t reg, uint32_t &value);
  bool reset_chip_();
  bool load_rf_config_(uint8_t tx, uint8_t rx);
  bool set_crc_(bool enable);
  bool send_(std::span<const uint8_t> request, uint8_t last_bits);
  PN5180Result iso15693_answer_();

  void set_state_(PN5180State state, uint32_t now);
  void finish_(PN5180Result result);
  void fail_(const LogString *reason);
  bool chip_fault_(uint32_t irq, uint32_t now);
  void read_answer_();
  void continue_scan_();
  // All return true if the search goes on with another request
  bool inventory_result_();
  bool start_iso14443a_();
#ifdef USE_PN5180_RECEIVER_OPTIONS
  bool set_register_field_(uint8_t reg, uint32_t mask, uint32_t value);
#endif
  bool reqa_result_();
  bool anticollision_result_();
  bool select_result_();
  bool block_result_();
  void scan_answer_missing_(const LogString *message);
  bool current_is_iso15693_() const;
  void free_ndef_buffer_();
  // Reads the memory of the tag in scan_uid_, which is new, from its start on
  bool start_read_();
  void read_next_();
  std::span<const uint8_t> scan_uid_span_() const { return {this->scan_uid_.data(), this->scan_uid_size_}; }
  // The whole answer: an ISO 14443 A answer has no flag byte
  std::span<const uint8_t> answer_() const { return {this->response_.data(), this->response_length_}; }
  // An empty UID stands for a search that found no tag
  void finalize_scan_(std::span<const uint8_t> uid, protocol::NdefResult parsed);
  bool is_current_(std::span<const uint8_t> uid) const;
  const char *tag_type_() const;
  void remove_tag_();

  static constexpr uint32_t RF_ON_TIMEOUT_MS = 50;
  // A tag needs 0.6 ms (ST25DV) to start in the field
  static constexpr uint32_t FIELD_GUARD_MS = 5;
  // The longest request, 262 bytes with its CRC, takes about 80 ms at 26.5 kbit/s
  static constexpr uint32_t TX_TIMEOUT_MS = 120;
  // Time for the first byte of the answer after the request is out
  static constexpr uint32_t RESPONSE_START_TIMEOUT_MS = 50;
  // 508 bytes at 26.5 kbit/s take about 155 ms
  static constexpr uint32_t RX_TIMEOUT_MS = 200;
  // Consecutive searches without the tag before it counts as removed, and consecutive searches in which the
  // memory of a new tag did not answer before the tag is reported without an NDEF message
  static constexpr uint8_t MISS_THRESHOLD = 3;

  // False if the IRQ pin shows that the chip has nothing new; always true without the pin
  bool irq_pending_();

  GPIOPin *reset_pin_{nullptr};
  // Optional: wakes loop() when the chip has something, instead of the next pass of the main loop
  InternalGPIOPin *irq_pin_{nullptr};
  // The tag in the field
  std::optional<nfc::NfcTag> current_tag_;
#ifdef PN5180_ON_TAG_COUNT
  AutomationList<PN5180_ON_TAG_COUNT, std::string, const nfc::NfcTag &> tag_automations_;
#endif
#ifdef PN5180_ON_TAG_REMOVED_COUNT
  AutomationList<PN5180_ON_TAG_REMOVED_COUNT, std::string, const nfc::NfcTag &> tag_removed_automations_;
#endif
  uint32_t state_start_{0};
#ifdef ESPHOME_LOG_HAS_VERBOSE
  uint32_t scan_start_{0};
#endif
  // IRQ_STATUS bits seen since the last IRQ_CLEAR; reading the register may clear them (EEPROM setting)
  uint32_t irq_{0};
  // Length of the answer in response_, flag byte included
  uint16_t response_length_{0};
  std::array<uint8_t, protocol::MAX_RESPONSE_SIZE> response_{};
  std::array<uint8_t, protocol::EEPROM_VERSIONS_SIZE> versions_{};
  PN5180State state_{PN5180State::PN5180_STATE_IDLE};
  PN5180Result result_{PN5180Result::PN5180_RESULT_OK};
  uint8_t tag_error_code_{0};
  uint8_t miss_count_{0};
  uint8_t session_id_{0};
  // From the EEPROM of the chip
  bool irq_active_high_{true};
  // The tag the memory of which is read, and how far
  std::array<uint8_t, protocol::ISO14443A_MAX_UID_SIZE> scan_uid_{};
  // The part of the UID the anticollision of the current cascade level returned
  std::array<uint8_t, protocol::ISO14443A_LEVEL_SIZE> scan_level_{};
  // The tag the memory of which was not read, for read_failures_
  std::array<uint8_t, protocol::ISO14443A_MAX_UID_SIZE> failed_uid_{};
  uint8_t failed_uid_size_{0};
  uint8_t scan_uid_size_{0};
  uint8_t cascade_level_{0};
#ifdef USE_PN5180_RECEIVER_OPTIONS
  uint8_t rx_gain_{protocol::RECEIVER_AS_LOADED};
  uint8_t rx_min_level_{protocol::RECEIVER_AS_LOADED};
#endif
  // Block of an ISO 15693 tag or page of a Type 2 tag
  uint8_t scan_block_{0};
  // The tag the search is at speaks ISO 14443 A
  bool iso14443a_ : 1 {false};
  // The READ under way only shows that the last page of the message can be read
  bool confirm_read_ : 1 {false};
  bool request_sent_ : 1 {false};
  uint8_t read_failures_{0};
  PN5180ScanStep scan_{PN5180ScanStep::PN5180_SCAN_STEP_NONE};
  // Holds the NDEF message while the memory of a new tag is read
  uint16_t ndef_buffer_size_{0};
  uint8_t *ndef_buffer_{nullptr};
  protocol::NdefParser ndef_;
};

}  // namespace esphome::pn5180
