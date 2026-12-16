#include "pn5180.h"

#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cinttypes>
#include <memory>

namespace esphome::pn5180 {

ESPHOME_LOG_TAG(TAG, "pn5180");

using State = PN5180State;
using Result = PN5180Result;
using ScanStep = PN5180ScanStep;
using protocol::NdefResult;

static const char *const TAG_TYPE_ISO15693 = "ISO 15693";
static const char *const TAG_TYPE_5 = "NFC Forum Type 5";
static const char *const TAG_TYPE_ISO14443A = "ISO 14443 A";

void PN5180::setup() {
  if (!this->reset_chip_()) {
    this->mark_failed(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }
  if (this->irq_pin_ == nullptr) {
    return;
  }
  // The polarity of the pin is a setting in the EEPROM of the chip
  static constexpr uint8_t READ_IRQ_PIN_CONFIG[] = {protocol::INSTRUCTION_READ_EEPROM, protocol::EEPROM_IRQ_PIN_CONFIG,
                                                    1};
  uint8_t pin_config = 0;
  if (!this->write_frame_(READ_IRQ_PIN_CONFIG) || !this->read_frame({&pin_config, 1})) {
    this->mark_failed(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }
  this->irq_active_high_ = (pin_config & protocol::IRQ_PIN_ACTIVE_HIGH) != 0;
  setup_wake_interrupt(this->irq_pin_, this,
                       this->irq_active_high_ ? gpio::INTERRUPT_RISING_EDGE : gpio::INTERRUPT_FALLING_EDGE);
}

bool PN5180::irq_pending_() {
  return this->irq_pin_ == nullptr || this->irq_pin_->digital_read() == this->irq_active_high_;
}

void PN5180::dump_config() {
  ESP_LOGCONFIG(TAG,
                "PN5180:\n"
                "  Product version: %u.%u\n"
                "  Firmware version: %u.%u\n"
                "  EEPROM version: %u.%u",
                this->versions_[1], this->versions_[0], this->versions_[3], this->versions_[2], this->versions_[5],
                this->versions_[4]);
  LOG_PIN("  Reset Pin: ", this->reset_pin_);
  if (this->irq_pin_ != nullptr) {
    LOG_PIN("  IRQ Pin: ", this->irq_pin_);
    ESP_LOGCONFIG(TAG, "  IRQ active: %s", this->irq_active_high_ ? LOG_STR_LITERAL("high") : LOG_STR_LITERAL("low"));
  }
#ifdef USE_PN5180_RECEIVER_OPTIONS
  // What is configured, not what the registers hold: the chip may replace the gain while the field is on
  if (this->rx_gain_ != protocol::RECEIVER_AS_LOADED) {
    ESP_LOGCONFIG(TAG, "  RX gain: %u dB (configured)", protocol::RX_GAINS_DB[this->rx_gain_ & 0x03]);
  }
  if (this->rx_min_level_ != protocol::RECEIVER_AS_LOADED) {
    ESP_LOGCONFIG(TAG, "  RX minimum level: %u (configured)", this->rx_min_level_);
  }
#endif
  LOG_UPDATE_INTERVAL(this);
}

void PN5180::update() {
  // A session of another component keeps the field for itself
  if (this->state_ != State::PN5180_STATE_IDLE) {
    return;
  }
#ifdef ESPHOME_LOG_HAS_VERBOSE
  this->scan_start_ = App.get_loop_component_start_time();
#endif
  this->scan_ = this->begin_session() ? ScanStep::PN5180_SCAN_STEP_INVENTORY : ScanStep::PN5180_SCAN_STEP_NONE;
  this->continue_scan_();
}

void PN5180::loop() {
  if (this->state_ == State::PN5180_STATE_IDLE || this->state_ == State::PN5180_STATE_FIELD_READY) {
    this->disable_loop();
    return;
  }
  // With the IRQ pin the register is read only when the chip has something new. What was read is cleared then, so
  // that the pin goes back and the next flag gives an edge again; a flag that came in between keeps the pin active
  // and is read with the next pass.
  uint32_t irq = 0;
  if (this->irq_pending_() &&
      (!this->read_register_(protocol::REGISTER_IRQ_STATUS, irq) ||
       (this->irq_pin_ != nullptr && irq != 0 &&
        !this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER, protocol::REGISTER_IRQ_CLEAR, irq)))) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    this->continue_scan_();
    return;
  }
  this->irq_ |= irq;
  const uint32_t now = App.get_loop_component_start_time();
  uint32_t elapsed = now - this->state_start_;

  if (!this->chip_fault_(this->irq_, now)) {
    switch (this->state_) {
      case State::PN5180_STATE_WAIT_RF_ON:
        if (this->irq_ & protocol::IRQ_RF_ACTIVE_ERROR) {
          ESP_LOGW(TAG, "Field not switched on: another field nearby");
          this->set_state_(State::PN5180_STATE_IDLE, now);
          this->result_ = Result::PN5180_RESULT_FIELD_ERROR;
        } else if (this->irq_ & protocol::IRQ_TX_RFON) {
          this->set_state_(State::PN5180_STATE_FIELD_GUARD, now);
        } else if (elapsed > RF_ON_TIMEOUT_MS) {
          this->fail_(LOG_STR("Field not switched on"));
        }
        break;
      case State::PN5180_STATE_FIELD_GUARD:
        if (elapsed >= FIELD_GUARD_MS) {
          this->set_state_(State::PN5180_STATE_FIELD_READY, now);
          this->result_ = Result::PN5180_RESULT_OK;
          if (this->scan_ == ScanStep::PN5180_SCAN_STEP_INVENTORY) {
            this->transceive(protocol::ISO15693_INVENTORY);
          } else if (this->scan_ == ScanStep::PN5180_SCAN_STEP_REQA) {
            static constexpr uint8_t REQA[] = {protocol::ISO14443A_REQA};
            this->send_(REQA, protocol::ISO14443A_REQA_BITS);
          }
        }
        break;
      case State::PN5180_STATE_WAIT_TX_IRQ:
        if (!(this->irq_ & protocol::IRQ_TX)) {
          if (elapsed > TX_TIMEOUT_MS) {
            this->fail_(LOG_STR("Request not sent"));
          }
          break;
        }
        // A tag answers within a few milliseconds: the answer is often there with the same pass
        this->set_state_(State::PN5180_STATE_WAIT_RX_SOF, now);
        elapsed = 0;
        [[fallthrough]];
      case State::PN5180_STATE_WAIT_RX_SOF:
        if (this->irq_ & protocol::IRQ_RX) {
          this->read_answer_();
        } else if ((this->irq_ & protocol::IRQ_RX_SOF_DET) && !this->iso14443a_) {
          // With ISO 14443 A the chip sets this flag behind every request, also in an empty field (seen with
          // firmware 4.0): it says nothing about an answer there
          this->set_state_(State::PN5180_STATE_WAIT_RX_IRQ, now);
        } else if (elapsed > RESPONSE_START_TIMEOUT_MS) {
#ifdef ESPHOME_LOG_HAS_VERBOSE
          uint32_t rf_status = 0;
          uint32_t rx_status = 0;
          if (this->read_register_(protocol::REGISTER_RF_STATUS, rf_status) &&
              this->read_register_(protocol::REGISTER_RX_STATUS, rx_status)) {
            ESP_LOGV(TAG, "No answer: IRQ 0x%08" PRIX32 ", RF_STATUS 0x%08" PRIX32 ", RX_STATUS 0x%08" PRIX32,
                     this->irq_, rf_status, rx_status);
          }
#endif
          this->finish_(Result::PN5180_RESULT_NO_RESPONSE);
        }
        break;
      case State::PN5180_STATE_WAIT_RX_IRQ:
        if (this->irq_ & protocol::IRQ_RX) {
          this->read_answer_();
        } else if (elapsed > RX_TIMEOUT_MS) {
          ESP_LOGD(TAG, "Answer not finished in time");
          this->finish_(Result::PN5180_RESULT_RX_ERROR);
        }
        break;
      case State::PN5180_STATE_IDLE:
      case State::PN5180_STATE_FIELD_READY:
        break;
    }
  }
  this->continue_scan_();
}

// True if the chip reported a fault, which ends the session
bool PN5180::chip_fault_(uint32_t irq, uint32_t now) {
  if (irq & protocol::IRQ_GENERAL_ERROR) {
    this->fail_(LOG_STR("Chip reported an error"));
    return true;
  }
  if (irq & protocol::IRQ_TEMPSENS_ERROR) {
    // The chip has switched the field off itself
    ESP_LOGW(TAG, "Field switched off: chip too hot");
    this->set_state_(State::PN5180_STATE_IDLE, now);
    this->result_ = Result::PN5180_RESULT_FIELD_ERROR;
    return true;
  }
  return false;
}

bool PN5180::begin_session() {
  if (this->is_failed() || this->state_ != State::PN5180_STATE_IDLE) {
    return false;
  }
  // 00h: the chip checks for another field before switching its own on
  static constexpr uint8_t RF_ON[] = {protocol::INSTRUCTION_RF_ON, 0x00};
  this->iso14443a_ = false;
  // The flags of the time before go first: an error the chip reports for one of the writes below has to stay, it
  // is seen while waiting for the field. ISO 15693 needs the CRC both ways.
  if (!this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER, protocol::REGISTER_IRQ_CLEAR, protocol::IRQ_ALL) ||
      !this->load_rf_config_(protocol::RF_CONFIG_ISO15693_TX, protocol::RF_CONFIG_ISO15693_RX) ||
      !this->set_crc_(true) || !this->write_frame_(RF_ON)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return true;
  }
  this->irq_ = 0;
  this->session_id_++;
  this->result_ = Result::PN5180_RESULT_PENDING;
  this->set_state_(State::PN5180_STATE_WAIT_RF_ON, App.get_loop_component_start_time());
  return true;
}

bool PN5180::load_rf_config_(uint8_t tx, uint8_t rx) {
  const uint8_t load_rf_config[] = {protocol::INSTRUCTION_LOAD_RF_CONFIG, tx, rx};
  bool ok = this->write_frame_(load_rf_config);
#ifdef USE_PN5180_RECEIVER_OPTIONS
  // The receiver settings the chip has just loaded are made for the antenna of its maker and can be too sensitive
  // for another one: the receiver then takes noise for the start of an answer
  if (ok && this->rx_gain_ != protocol::RECEIVER_AS_LOADED) {
    ok = this->set_register_field_(protocol::REGISTER_RF_CONTROL_RX, protocol::RF_CONTROL_RX_GAIN_MASK, this->rx_gain_);
  }
  if (ok && this->rx_min_level_ != protocol::RECEIVER_AS_LOADED) {
    ok = this->set_register_field_(protocol::REGISTER_SIGPRO_RM_CONFIG, protocol::SIGPRO_RM_CONFIG_MIN_LEVEL_MASK,
                                   static_cast<uint32_t>(this->rx_min_level_)
                                       << protocol::SIGPRO_RM_CONFIG_MIN_LEVEL_SHIFT);
  }
#endif
#ifdef ESPHOME_LOG_HAS_VERBOSE
  uint32_t crc_rx = 0;
  uint32_t crc_tx = 0;
  if (ok && this->read_register_(protocol::REGISTER_CRC_RX_CONFIG, crc_rx) &&
      this->read_register_(protocol::REGISTER_CRC_TX_CONFIG, crc_tx)) {
    ESP_LOGV(TAG, "After LOAD_RF_CONFIG: CRC_RX_CONFIG 0x%08" PRIX32 ", CRC_TX_CONFIG 0x%08" PRIX32, crc_rx, crc_tx);
  }
#endif
  return ok;
}

// The datasheet does not say what LOAD_RF_CONFIG leaves the CRC as, so it is always set
bool PN5180::set_crc_(bool enable) {
  const uint8_t instruction =
      enable ? protocol::INSTRUCTION_WRITE_REGISTER_OR_MASK : protocol::INSTRUCTION_WRITE_REGISTER_AND_MASK;
  const uint32_t mask = enable ? protocol::CRC_CONFIG_ENABLE : ~protocol::CRC_CONFIG_ENABLE;
  return this->write_register_(instruction, protocol::REGISTER_CRC_RX_CONFIG, mask) &&
         this->write_register_(instruction, protocol::REGISTER_CRC_TX_CONFIG, mask);
}

void PN5180::on_powerdown() {
  // RESET_N low is the hard power-down of the chip: the field is off, regulators and oscillator are in low power.
  // setup() takes the chip out of it.
  this->reset_pin_->digital_write(false);
}

void PN5180::end_session() {
  if (this->state_ == State::PN5180_STATE_IDLE) {
    return;
  }
  static constexpr uint8_t RF_OFF[] = {protocol::INSTRUCTION_RF_OFF, 0x00};
  if (!this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER_AND_MASK, protocol::REGISTER_SYSTEM_CONFIG,
                             ~protocol::SYSTEM_CONFIG_COMMAND_MASK) ||
      !this->write_frame_(RF_OFF)) {
    // The reset switches the field off as well
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }
  this->set_state_(State::PN5180_STATE_IDLE, App.get_loop_component_start_time());
  // A request that was under way has no answer any more
  if (this->result_ == Result::PN5180_RESULT_PENDING) {
    this->result_ = Result::PN5180_RESULT_NO_RESPONSE;
  }
}

bool PN5180::transceive(std::span<const uint8_t> request) { return this->send_(request, 0); }

// last_bits: how many bits of the last byte are sent, 0 for all of them
bool PN5180::send_(std::span<const uint8_t> request, uint8_t last_bits) {
  if (this->state_ != State::PN5180_STATE_FIELD_READY || request.empty() ||
      request.size() > protocol::MAX_REQUEST_SIZE) {
    return false;
  }
  const uint8_t send_data[] = {protocol::INSTRUCTION_SEND_DATA, last_bits};
  uint32_t rf_status = 0;
  this->request_sent_ = false;
  // Nothing looks at the chip between two requests
  uint32_t irq = 0;
  if (!this->read_register_(protocol::REGISTER_IRQ_STATUS, irq)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return true;
  }
  if (this->chip_fault_(irq, App.get_loop_component_start_time())) {
    return true;
  }
  // The flags are cleared before the writes, so that an error the chip reports for one of them is seen with the
  // request. Transceive starts from idle; SEND_DATA needs it waiting to transmit.
  if (!this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER, protocol::REGISTER_IRQ_CLEAR, protocol::IRQ_ALL) ||
      !this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER_AND_MASK, protocol::REGISTER_SYSTEM_CONFIG,
                             ~protocol::SYSTEM_CONFIG_COMMAND_MASK) ||
      !this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER_OR_MASK, protocol::REGISTER_SYSTEM_CONFIG,
                             protocol::SYSTEM_CONFIG_COMMAND_TRANSCEIVE) ||
      !this->read_register_(protocol::REGISTER_RF_STATUS, rf_status)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return true;
  }
  if (protocol::transceive_state(rf_status) != protocol::TRANSCEIVE_STATE_WAIT_TRANSMIT) {
    ESP_LOGV(TAG, "RF_STATUS 0x%08" PRIX32, rf_status);
    this->fail_(LOG_STR("Not ready to send"));
    return true;
  }
  // From here on the request may have gone out, whatever the chip says to the frame
  this->request_sent_ = true;
  if (!this->write_frame(send_data, request)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return true;
  }
  this->irq_ = 0;
  this->response_length_ = 0;
  this->tag_error_code_ = 0;
  this->result_ = Result::PN5180_RESULT_PENDING;
  this->set_state_(State::PN5180_STATE_WAIT_TX_IRQ, App.get_loop_component_start_time());
  return true;
}

bool PN5180::write_register_(uint8_t instruction, uint8_t reg, uint32_t value) {
  return this->write_frame_(protocol::write_register(instruction, reg, value));
}

bool PN5180::read_register_(uint8_t reg, uint32_t &value) {
  std::array<uint8_t, 4> data;
  if (!this->write_frame_(protocol::read_register(reg)) || !this->read_frame(data)) {
    return false;
  }
  value = protocol::register_value(data);
  return true;
}

bool PN5180::reset_chip_() {
  // RESET_N low for at least 10 us; the chip is ready 2.5 ms later
  pulse_reset(this->reset_pin_, {.low_ms = 1, .high_after_ms = 3});
  static constexpr uint8_t READ_VERSIONS[] = {protocol::INSTRUCTION_READ_EEPROM, protocol::EEPROM_VERSIONS,
                                              protocol::EEPROM_VERSIONS_SIZE};
  if (!this->write_frame_(READ_VERSIONS) || !this->read_frame(this->versions_)) {
    return false;
  }
  if (protocol::versions_missing(this->versions_)) {
    return false;
  }
  // The reset has cleared IRQ_ENABLE
  return this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER, protocol::REGISTER_IRQ_CLEAR, protocol::IRQ_ALL) &&
         this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER, protocol::REGISTER_IRQ_ENABLE,
                               protocol::IRQ_ENABLED);
}

void PN5180::set_state_(PN5180State state, uint32_t now) {
  this->state_ = state;
  this->state_start_ = now;
  const bool waiting = state != State::PN5180_STATE_IDLE && state != State::PN5180_STATE_FIELD_READY;
  if (waiting) {
    this->enable_loop();
  }
}

void PN5180::finish_(PN5180Result result) {
  // Back to idle, the field stays on
  if (!this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER_AND_MASK, protocol::REGISTER_SYSTEM_CONFIG,
                             ~protocol::SYSTEM_CONFIG_COMMAND_MASK)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }
  this->set_state_(State::PN5180_STATE_FIELD_READY, App.get_loop_component_start_time());
  this->result_ = result;
  this->status_clear_warning();
}

void PN5180::fail_(const LogString *reason) {
  ESP_LOGW(TAG, "%s, resetting the chip", LOG_STR_ARG(reason));
  this->status_set_warning(reason);
  if (!this->reset_chip_()) {
    ESP_LOGW(TAG, "No answer after the reset");
  }
  this->set_state_(State::PN5180_STATE_IDLE, App.get_loop_component_start_time());
  this->result_ = Result::PN5180_RESULT_FAILED;
}

void PN5180::read_answer_() {
  uint32_t rx_status = 0;
  if (!this->read_register_(protocol::REGISTER_RX_STATUS, rx_status)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }
  const uint16_t length = protocol::rx_length(rx_status);
  if (this->iso14443a_ && protocol::rx_is_nak(rx_status)) {
    // The tag refuses the request; which of its NAK codes it sent is not known
    ESP_LOGV(TAG, "Tag answered with NAK");
    this->finish_(Result::PN5180_RESULT_TAG_ERROR);
    return;
  }
  if (protocol::rx_failed(rx_status) || length == 0 || length > protocol::MAX_RESPONSE_SIZE) {
    ESP_LOGV(TAG, "Receive error: RX_STATUS 0x%08" PRIX32, rx_status);
    this->finish_(Result::PN5180_RESULT_RX_ERROR);
    return;
  }
  // READ_DATA only after RX_IRQ: without a received answer the chip returns invalid data without an error
  static constexpr uint8_t READ_DATA[] = {protocol::INSTRUCTION_READ_DATA, 0x00};
  if (!this->write_frame_(READ_DATA) || !this->read_frame(std::span<uint8_t>(this->response_.data(), length))) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }
  this->response_length_ = length;
  this->finish_(this->iso14443a_ ? Result::PN5180_RESULT_OK : this->iso15693_answer_());
}

// The first byte of an ISO 15693 answer holds the flags
PN5180Result PN5180::iso15693_answer_() {
  if (this->response_[0] & protocol::ISO15693_RESPONSE_FLAG_ERROR) {
    // An error answer has a code behind the flags: without it the answer is not one of a tag that refuses
    if (this->response_length_ < 2) {
      return Result::PN5180_RESULT_RX_ERROR;
    }
    this->tag_error_code_ = this->response_[1];
    ESP_LOGV(TAG, "Tag answered with error 0x%02X", this->tag_error_code_);
    return Result::PN5180_RESULT_TAG_ERROR;
  }
  return Result::PN5180_RESULT_OK;
}

// Takes the tag search on once its request has a result, and ends it when nothing is left to ask
void PN5180::continue_scan_() {
  while (this->scan_ != ScanStep::PN5180_SCAN_STEP_NONE && this->result_ != Result::PN5180_RESULT_PENDING) {
    bool more = false;
    // A failure of the reader says nothing about the tag: the search ends without a result
    const bool reader_failed =
        this->result_ == Result::PN5180_RESULT_FAILED || this->result_ == Result::PN5180_RESULT_FIELD_ERROR;
    switch (reader_failed ? ScanStep::PN5180_SCAN_STEP_NONE : this->scan_) {
      case ScanStep::PN5180_SCAN_STEP_INVENTORY:
        more = this->inventory_result_();
        break;
      case ScanStep::PN5180_SCAN_STEP_REQA:
        more = this->reqa_result_();
        break;
      case ScanStep::PN5180_SCAN_STEP_ANTICOLLISION:
        more = this->anticollision_result_();
        break;
      case ScanStep::PN5180_SCAN_STEP_SELECT:
        more = this->select_result_();
        break;
      case ScanStep::PN5180_SCAN_STEP_READ_NDEF:
        more = this->block_result_();
        break;
      case ScanStep::PN5180_SCAN_STEP_NONE:
        break;
    }
    if (!more) {
      this->ndef_.reset();
      this->free_ndef_buffer_();
      this->scan_ = ScanStep::PN5180_SCAN_STEP_NONE;
#ifdef ESPHOME_LOG_HAS_VERBOSE
      ESP_LOGV(TAG, "Search took %" PRIu32 " ms", App.get_loop_component_start_time() - this->scan_start_);
#endif
      this->end_session();
    }
  }
}

bool PN5180::inventory_result_() {
  const Result result = this->result_;
  if (result == Result::PN5180_RESULT_NO_RESPONSE) {
    return this->start_iso14443a_();
  }
  // Only a search that ran tells whether a tag is there. A damaged answer, or one that is no inventory answer,
  // says that an ISO 15693 tag may be there, so a reported one stays. It says nothing about an ISO 14443 A tag.
  std::array<uint8_t, protocol::ISO15693_UID_SIZE> uid;
  if (result != Result::PN5180_RESULT_OK || !protocol::inventory_uid(this->response(), uid)) {
    ESP_LOGV(TAG, "Inventory answer of %u bytes not understood", this->response_length_);
    // Whether an ISO 14443 A tag is there, reported or new, is for its own part of the search to say
    return !this->current_is_iso15693_() && this->start_iso14443a_();
  }
  std::copy(uid.begin(), uid.end(), this->scan_uid_.begin());
  this->scan_uid_size_ = uid.size();
  return this->start_read_();
}

// No ISO 15693 tag answered: the field stays on and the chip is set for ISO 14443 A, which wants the field
// unmodulated for 5 ms before the first request
bool PN5180::start_iso14443a_() {
  if (!this->load_rf_config_(protocol::RF_CONFIG_ISO14443A_TX, protocol::RF_CONFIG_ISO14443A_RX) ||
      !this->set_crc_(false)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return false;
  }
  this->iso14443a_ = true;
  this->scan_uid_size_ = 0;
  this->cascade_level_ = 0;
  this->scan_ = ScanStep::PN5180_SCAN_STEP_REQA;
  this->result_ = Result::PN5180_RESULT_PENDING;
  this->set_state_(State::PN5180_STATE_FIELD_GUARD, App.get_loop_component_start_time());
  return true;
}

#ifdef USE_PN5180_RECEIVER_OPTIONS
bool PN5180::set_register_field_(uint8_t reg, uint32_t mask, uint32_t value) {
  return this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER_AND_MASK, reg, ~mask) &&
         (value == 0 || this->write_register_(protocol::INSTRUCTION_WRITE_REGISTER_OR_MASK, reg, value));
}
#endif

bool PN5180::reqa_result_() {
  const Result result = this->result_;
  if (result == Result::PN5180_RESULT_OK && this->response_length_ == protocol::ISO14443A_ATQA_SIZE) {
    this->scan_ = ScanStep::PN5180_SCAN_STEP_ANTICOLLISION;
    this->send_(protocol::anticollision_request(this->cascade_level_), 0);
    return true;
  }
  // A damaged answer comes from several tags at once, or from one at the edge of the field: none is reported, and
  // as with ISO 15693 only a search without any answer counts as one without a tag. A reported ISO 15693 tag is
  // gone either way: it did not answer the inventory of this search.
  if (result == Result::PN5180_RESULT_NO_RESPONSE || this->current_is_iso15693_()) {
    this->read_failures_ = 0;
    this->finalize_scan_({}, NdefResult::NDEF_RESULT_NOT_FORMATTED);
  }
  return false;
}

// A tag that answered the REQA gave no usable answer to a later request, or none at all: an ISO 14443 A tag is
// there, so a reported one stays. A reported ISO 15693 tag did not answer the inventory of this search.
void PN5180::scan_answer_missing_(const LogString *message) {
  ESP_LOGD(TAG, "%s", LOG_STR_ARG(message));
  if (this->current_is_iso15693_()) {
    this->read_failures_ = 0;
    this->finalize_scan_({}, NdefResult::NDEF_RESULT_NOT_FORMATTED);
  }
}

// The UID of an ISO 15693 tag has 8 bytes, that of an ISO 14443 A tag 4, 7 or 10
bool PN5180::current_is_iso15693_() const {
  return this->current_tag_.has_value() && this->current_tag_->get_uid().size() == protocol::ISO15693_UID_SIZE;
}

bool PN5180::anticollision_result_() {
  if (this->result_ != Result::PN5180_RESULT_OK || !protocol::level_valid(this->answer_())) {
    this->scan_answer_missing_(
        LOG_STR("Anticollision failed: more than one tag in the field, or the tag is at its edge"));
    return false;
  }
  std::copy_n(this->response_.begin(), this->scan_level_.size(), this->scan_level_.begin());
  // The select and its answer carry a CRC
  if (!this->set_crc_(true)) {
    this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return false;
  }
  this->scan_ = ScanStep::PN5180_SCAN_STEP_SELECT;
  this->send_(protocol::select_request(this->cascade_level_, this->scan_level_), 0);
  return true;
}

bool PN5180::select_result_() {
  if (this->result_ != Result::PN5180_RESULT_OK || this->response_length_ != 1) {
    this->scan_answer_missing_(LOG_STR("Select failed"));
    return false;
  }
  const uint8_t sak = this->response_[0];
  const bool goes_on = (sak & protocol::ISO14443A_SAK_CASCADE) != 0;
  const size_t size = protocol::append_level(this->scan_level_, goes_on, this->scan_uid_, this->scan_uid_size_);
  if (size == 0 || (goes_on && ++this->cascade_level_ == protocol::ISO14443A_CASCADE_LEVELS)) {
    this->scan_answer_missing_(LOG_STR("UID not understood"));
    return false;
  }
  this->scan_uid_size_ = size;
  if (goes_on) {
    if (!this->set_crc_(false)) {
      this->fail_(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
      return false;
    }
    this->scan_ = ScanStep::PN5180_SCAN_STEP_ANTICOLLISION;
    this->send_(protocol::anticollision_request(this->cascade_level_), 0);
    return true;
  }
  if (sak != protocol::ISO14443A_SAK_TYPE2) {
    // Not a Type 2 tag (MIFARE Classic, a tag that speaks ISO 14443-4): known by its UID only
    ESP_LOGV(TAG, "SAK 0x%02X: memory not read", sak);
    this->ndef_.reset();
    this->finalize_scan_(this->scan_uid_span_(), NdefResult::NDEF_RESULT_NOT_FORMATTED);
    return false;
  }
  return this->start_read_();
}

bool PN5180::start_read_() {
  if (this->is_current_(this->scan_uid_span_())) {
    this->finalize_scan_(this->scan_uid_span_(), NdefResult::NDEF_RESULT_NOT_FORMATTED);
    return false;
  }
  // A new tag: its memory is read from the start on before it is reported
  this->ndef_.reset(this->iso14443a_ ? protocol::NdefLayout::NDEF_LAYOUT_TYPE2
                                     : protocol::NdefLayout::NDEF_LAYOUT_TYPE5);
  this->scan_block_ = 0;
  this->confirm_read_ = false;
  this->scan_ = ScanStep::PN5180_SCAN_STEP_READ_NDEF;
  this->read_next_();
  return true;
}

void PN5180::read_next_() {
  if (this->iso14443a_) {
    this->send_(protocol::read_pages_request(this->scan_block_), 0);
    return;
  }
  const std::span<const uint8_t, protocol::ISO15693_UID_SIZE> uid(this->scan_uid_.data(), protocol::ISO15693_UID_SIZE);
  this->transceive(protocol::read_single_block_request(uid, this->scan_block_));
}

bool PN5180::block_result_() {
  const Result result = this->result_;
  NdefResult parsed = NdefResult::NDEF_RESULT_NOT_FORMATTED;
  // An ISO 15693 answer starts with its flag byte; a Type 2 tag answers a READ with 16 bytes
  const std::span<const uint8_t> data = this->iso14443a_ ? this->answer_() : this->response();
  const uint8_t step = this->iso14443a_ ? protocol::TYPE2_READ_PAGES : 1;
  const bool read = result == Result::PN5180_RESULT_OK && !data.empty() &&
                    (!this->iso14443a_ || data.size() == protocol::TYPE2_READ_SIZE);
  const bool confirming = this->confirm_read_;
  this->confirm_read_ = false;
  if (confirming) {
    // A message whose last page cannot be read was put together from other pages
    parsed = read ? NdefResult::NDEF_RESULT_MESSAGE : NdefResult::NDEF_RESULT_NO_MESSAGE;
  } else if (read) {
    parsed = this->ndef_.feed(data);
    if (parsed == NdefResult::NDEF_RESULT_NEED_BUFFER) {
      // Only as large as this message, and only until the tag is reported
      const size_t size = this->ndef_.message_size();
      this->free_ndef_buffer_();
      this->ndef_buffer_ = RAMAllocator<uint8_t>().allocate(size);
      if (this->ndef_buffer_ == nullptr) {
        ESP_LOGW(TAG, "No memory for the NDEF message of %u bytes", static_cast<unsigned>(size));
        parsed = NdefResult::NDEF_RESULT_NO_MESSAGE;
      } else {
        this->ndef_buffer_size_ = size;
        parsed = this->ndef_.resume({this->ndef_buffer_, size});
      }
    }
    if (parsed == NdefResult::NDEF_RESULT_NEED_MORE) {
      if (this->scan_block_ <= protocol::ISO15693_LAST_BLOCK - step) {
        this->scan_block_ += step;
        this->read_next_();
        return true;
      }
      ESP_LOGD(TAG, "No NDEF message within the first 256 blocks or pages");
      parsed = NdefResult::NDEF_RESULT_NO_MESSAGE;
    }
    if (parsed == NdefResult::NDEF_RESULT_MESSAGE && this->iso14443a_) {
      // A Type 2 tag answers a READ that reaches a page it does not give out with the pages from 0 on in its
      // place, without a sign of it. Only the page a READ starts at is sure to be the one asked for, so the last
      // page of the message is read once more by itself.
      const uint8_t last_page = static_cast<uint8_t>((this->ndef_.consumed() - 1) / protocol::TYPE2_PAGE_SIZE);
      if (last_page != this->scan_block_) {
        this->confirm_read_ = true;
        this->scan_block_ = last_page;
        this->read_next_();
        return true;
      }
    }
  }
  if (!read) {
    // The failures count for one tag: another one starts anew
    const std::span<const uint8_t> uid = this->scan_uid_span_();
    if (!std::equal(uid.begin(), uid.end(), this->failed_uid_.begin(),
                    this->failed_uid_.begin() + this->failed_uid_size_)) {
      std::copy(uid.begin(), uid.end(), this->failed_uid_.begin());
      this->failed_uid_size_ = uid.size();
      this->read_failures_ = 0;
    }
    // An ISO 15693 tag that answers with an error code has said that it has nothing to read. "No information
    // given" is none of these: an ST25DV answers with it while its I2C side is in use. Nor is the NAK of a Type 2
    // tag, which it also sends for a request that reached it damaged, and its code is not read.
    const bool refused = result == Result::PN5180_RESULT_TAG_ERROR && !this->iso14443a_ &&
                         this->tag_error_code_ != protocol::ISO15693_ERROR_NO_INFORMATION;
    if (!refused && ++this->read_failures_ < MISS_THRESHOLD) {
      // No answer says nothing about the memory: the tag may just be at the edge of the field. It stays unreported
      // and the next search reads it again.
      ESP_LOGD(TAG, "Block %u of the tag not read", this->scan_block_);
      this->finalize_scan_({}, parsed);
      return false;
    }
    // The tag is not read again while it stays in the field
    ESP_LOGW(TAG, "Block %u of the tag not read: reported without an NDEF message", this->scan_block_);
  }
  if (parsed == NdefResult::NDEF_RESULT_TOO_LONG) {
    ESP_LOGW(TAG, "NDEF message of %u bytes not read: longer than %u bytes", this->ndef_.message_size(),
             static_cast<unsigned>(protocol::MAX_NDEF_SIZE));
  }
  this->finalize_scan_(this->scan_uid_span_(), parsed);
  return false;
}

void PN5180::free_ndef_buffer_() {
  if (this->ndef_buffer_ != nullptr) {
    RAMAllocator<uint8_t>().deallocate(this->ndef_buffer_, this->ndef_buffer_size_);
    this->ndef_buffer_ = nullptr;
  }
}

void PN5180::finalize_scan_(std::span<const uint8_t> uid, NdefResult parsed) {
  if (this->current_tag_.has_value()) {
    if (this->is_current_(uid)) {
      // Seeing this tag ends the row of failed reads of another one
      this->miss_count_ = 0;
      this->read_failures_ = 0;
      return;
    }
    if (uid.empty() && ++this->miss_count_ < MISS_THRESHOLD) {
      return;
    }
    this->remove_tag_();
  }
  if (uid.empty()) {
    return;
  }
  nfc::NfcTagUid tag_uid;
  for (uint8_t byte : uid) {
    tag_uid.push_back(byte);
  }
  nfc::NfcTag &tag = this->current_tag_.emplace(tag_uid, this->tag_type_());
  if (parsed == NdefResult::NDEF_RESULT_MESSAGE) {
    tag.set_ndef_message(make_unique<nfc::NdefMessage>(this->ndef_.message()));
  }
  this->miss_count_ = 0;
  this->read_failures_ = 0;
  char uid_buf[nfc::FORMAT_UID_BUFFER_SIZE];
  nfc::format_uid_to(uid_buf, uid);
  if (parsed == NdefResult::NDEF_RESULT_MESSAGE) {
    ESP_LOGD(TAG, "Tag found: %s (%s, NDEF message of %u bytes)", uid_buf, tag.get_tag_type().c_str(),
             static_cast<unsigned>(this->ndef_.message().size()));
  } else {
    ESP_LOGD(TAG, "Tag found: %s (%s, no NDEF message)", uid_buf, tag.get_tag_type().c_str());
  }
#ifdef PN5180_ON_TAG_COUNT
  this->tag_automations_.trigger(uid_buf, tag);
#endif
#ifdef NFC_TAG_LISTENER_COUNT
  for (auto *listener : this->tag_listeners_) {
    listener->tag_on(tag);
  }
#endif
}

const char *PN5180::tag_type_() const {
  if (this->iso14443a_) {
    return this->ndef_.formatted() ? nfc::NFC_FORUM_TYPE_2 : TAG_TYPE_ISO14443A;
  }
  return this->ndef_.formatted() ? TAG_TYPE_5 : TAG_TYPE_ISO15693;
}

bool PN5180::is_current_(std::span<const uint8_t> uid) const {
  if (!this->current_tag_.has_value()) {
    return false;
  }
  const auto &current = this->current_tag_->get_uid();
  return std::equal(current.begin(), current.end(), uid.begin(), uid.end());
}

void PN5180::remove_tag_() {
  if (!this->current_tag_.has_value()) {
    return;
  }
  nfc::NfcTag &tag = *this->current_tag_;
  char uid_buf[nfc::FORMAT_UID_BUFFER_SIZE];
  nfc::format_uid_to(uid_buf, tag.get_uid());
  ESP_LOGD(TAG, "Tag removed: %s", uid_buf);
#ifdef PN5180_ON_TAG_REMOVED_COUNT
  this->tag_removed_automations_.trigger(uid_buf, tag);
#endif
#ifdef NFC_TAG_LISTENER_COUNT
  for (auto *listener : this->tag_listeners_) {
    listener->tag_off(tag);
  }
#endif
  this->current_tag_.reset();
}

}  // namespace esphome::pn5180
