#include "esphome/core/defines.h"

#ifdef USE_MBUS_WIRED_ST25DV
#include "wired_port_st25dv.h"

#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

#include <algorithm>

// Port of the wired link layer to the mailbox of an ST25DV tag, through a PN5180 reader
namespace esphome::mbus {

using namespace st25dv_mailbox_codec;
using pn5180::PN5180Result;

ESPHOME_LOG_TAG(TAG, "mbus");

// In the order of St25dvPortStatus
PROGMEM_STRING_TABLE(St25dvPortStatuses, "ok", "the reader gives out no session", "the reader failed",
                     "the field is off", "no tag", "the tag is not from ST", "the tag does not answer",
                     "the tag refuses the request", "the meter does not supply the tag",
                     "the manufacturer has not authorized the mailbox", "the mailbox cannot be enabled", "not prepared",
                     "the datagram does not fit the mailbox", "the tag did not take the request",
                     "the tag did not acknowledge the request", "the mailbox was disabled under the request",
                     "the meter did not fetch the request", "the meter fetched the request and did not answer",
                     "the answer of the meter could not be read", "the answer of the meter ends inside its datagram",
                     "the answer of the meter is no valid datagram", "unknown");

static const LogString *status_to_str(St25dvPortStatus status) {
  return St25dvPortStatuses::get_log_str(static_cast<uint8_t>(status), St25dvPortStatuses::LAST_INDEX);
}

void St25dvPort::dump_config() { ESP_LOGCONFIG(TAG, "  Source: Wired NFC, mailbox of an ST25DV tag"); }

void St25dvPort::enter_(Step step, uint32_t now) {
  this->step_ = step;
  this->step_start_ = now;
  this->not_before_ = now;
}

St25dvPort::Outcome St25dvPort::outcome_() {
  // The result of the reader belongs to another session by now
  if (this->session_lost_()) {
    this->request_pending_ = false;
    return Outcome::OUTCOME_READER_ERROR;
  }
  switch (this->reader_->result()) {
    case PN5180Result::PN5180_RESULT_PENDING:
      return Outcome::OUTCOME_WAITING;
    case PN5180Result::PN5180_RESULT_OK:
      this->request_pending_ = false;
      return Outcome::OUTCOME_OK;
    case PN5180Result::PN5180_RESULT_NO_RESPONSE:
    case PN5180Result::PN5180_RESULT_RX_ERROR:
    case PN5180Result::PN5180_RESULT_TAG_ERROR:
      this->request_pending_ = false;
      return Outcome::OUTCOME_REFUSED;
    default:
      this->request_pending_ = false;
      return Outcome::OUTCOME_READER_ERROR;
  }
}

St25dvPort::Outcome St25dvPort::request_(std::span<const uint8_t> request, uint32_t now) {
  if (this->request_pending_) {
    return this->outcome_();
  }
  if (!this->holds_session_ || !this->reader_usable_ || this->session_lost_()) {
    return Outcome::OUTCOME_READER_ERROR;
  }
  if (!this->pause_over_(now)) {
    return Outcome::OUTCOME_WAITING;
  }
  if (!this->reader_->transceive(request)) {
    return Outcome::OUTCOME_READER_ERROR;
  }
  if (this->step_ == Step::STEP_WRITE_MESSAGE && this->reader_->request_sent()) {
    // The repetition of a Write Message the tag refused
    this->delivered_ = true;
  }
  this->request_pending_ = true;
  return Outcome::OUTCOME_WAITING;
}

bool St25dvPort::session_lost_() const {
  return !this->reader_->session_active() || this->reader_->session_id() != this->session_id_;
}

// Nothing more goes to the tag in this dialogue. A reader that switched its field off or reset itself has ended
// the session, which may be another port's by now.
void St25dvPort::reader_gave_up_() {
  this->reader_usable_ = false;
  if (this->session_lost_()) {
    this->holds_session_ = false;
  }
}

bool St25dvPort::register_(uint8_t &value) const { return register_value(this->reader_->response(), value); }

WiredPrepareResult St25dvPort::again_(St25dvPortStatus status, uint32_t now) {
  if (this->step_timed_out_(now)) {
    return this->fail_(status, now);
  }
  this->not_before_ = now + POLL_INTERVAL_MS;
  return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
}

WiredPrepareResult St25dvPort::fail_(St25dvPortStatus status, uint32_t now) {
  ESP_LOGW(TAG, "Wired NFC: not ready, %s", LOG_STR_ARG(status_to_str(status)));
  this->configuration_known_ = false;
  if (status == St25dvPortStatus::ST25DV_PORT_STATUS_READER_NOT_READY ||
      status == St25dvPortStatus::ST25DV_PORT_STATUS_READER_FAILED ||
      status == St25dvPortStatus::ST25DV_PORT_STATUS_FIELD_ERROR) {
    this->reader_gave_up_();
  }
  if (this->restore_write_needed_() >= 0) {
    this->restore_after_prepare_ = true;
    this->enter_(Step::STEP_RESTORE_MAILBOX, now);
    return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
  }
  this->step_ = Step::STEP_FAILED;
  return WiredPrepareResult::WIRED_PREPARE_RESULT_FAILED;
}

void St25dvPort::note_mb_ctrl_(uint8_t mb_ctrl) {
  ESP_LOGV(TAG, "Wired NFC: MB_CTRL_Dyn=0x%02X", mb_ctrl);
  this->last_mb_ctrl_ = mb_ctrl;
  this->mb_ctrl_seen_ = true;
  if ((mb_ctrl & MB_CTRL_MB_EN) != 0) {
    // Whatever enabled it last, the tag has it enabled
    this->on_unverified_ = false;
  }
  // The miss flags clear on reading, so each value counts, not only the last
  if ((mb_ctrl & MB_CTRL_HOST_MISS_MSG) != 0) {
    this->request_missed_ = true;
  }
  if ((mb_ctrl & MB_CTRL_RF_MISS_MSG) != 0) {
    ESP_LOGD(TAG, "Wired NFC: a mailbox message of the meter ran out unread");
  }
}

// What has to be written to MB_EN to leave the mailbox as it was found, -1 for nothing. A mailbox found enabled
// that may hold a request or a late answer is disabled first, which empties it.
int8_t St25dvPort::restore_write_needed_() const {
  if (!this->holds_session_ || !this->reader_usable_ || !this->found_known_) {
    return -1;
  }
  if (this->mailbox_ != Mailbox::MAILBOX_OFF && (!this->found_enabled_ || this->needs_reset_)) {
    return 0x00;
  }
  if (this->mailbox_ != Mailbox::MAILBOX_ON && this->found_enabled_) {
    return MB_CTRL_MB_EN;
  }
  return -1;
}

bool St25dvPort::restore_verify_needed_() const {
  return this->holds_session_ && this->reader_usable_ && this->found_known_ && this->on_unverified_ &&
         this->mailbox_ == Mailbox::MAILBOX_ON;
}

bool St25dvPort::restore_(uint32_t now) {
  for (;;) {
    if (!this->request_pending_) {
      const int8_t value = this->restore_write_needed_();
      if (value >= 0) {
        this->restore_write_ = static_cast<uint8_t>(value);
        // Until the tag acknowledges, the request may or may not have got through
        this->mailbox_ = Mailbox::MAILBOX_UNKNOWN;
      } else if (this->restore_verify_needed_()) {
        this->restore_write_ = RESTORE_VERIFY;
      } else {
        return true;
      }
    }
    const bool verify = this->restore_write_ == RESTORE_VERIFY;
    Outcome outcome =
        verify ? this->request_(read_dynamic_configuration(REGISTER_MB_CTRL_DYN), now)
               : this->request_(write_dynamic_configuration(REGISTER_MB_CTRL_DYN, this->restore_write_), now);
    uint8_t mb_ctrl = 0;
    if (outcome == Outcome::OUTCOME_OK && verify && !this->register_(mb_ctrl)) {
      outcome = Outcome::OUTCOME_REFUSED;
    }
    switch (outcome) {
      case Outcome::OUTCOME_WAITING:
        return false;
      case Outcome::OUTCOME_OK:
        if (verify) {
          this->note_mb_ctrl_(mb_ctrl);
          if ((mb_ctrl & MB_CTRL_MB_EN) == 0) {
            // Acknowledged and not done: asking again does not change that
            this->mailbox_ = Mailbox::MAILBOX_OFF;
            if (!this->restore_failed_) {
              ESP_LOGW(TAG, "Wired NFC: the mailbox stays disabled, the tag does not enable it");
            }
            this->restore_failed_ = true;
            return true;
          }
        } else if (this->restore_write_ == 0x00) {
          this->mailbox_ = Mailbox::MAILBOX_OFF;
          this->needs_reset_ = false;
        } else {
          this->mailbox_ = Mailbox::MAILBOX_ON;
          // Whether the tag took it shows the read of MB_CTRL_Dyn that follows
          this->on_unverified_ = true;
        }
        this->enter_(Step::STEP_RESTORE_MAILBOX, now);
        continue;
      case Outcome::OUTCOME_REFUSED:
        if (!this->step_timed_out_(now)) {
          this->not_before_ = now + POLL_INTERVAL_MS;
          return false;
        }
        if (verify) {
          // Enabled as far as the tag said; the next dialogue takes it as found enabled
          ESP_LOGD(TAG, "Wired NFC: the mailbox was enabled, MB_CTRL_Dyn could not be read behind that");
          return true;
        }
        if (!this->restore_failed_) {
          ESP_LOGW(TAG, "Wired NFC: the mailbox stays %s, the tag does not take the request",
                   this->restore_write_ == 0x00 ? LOG_STR_LITERAL("enabled") : LOG_STR_LITERAL("disabled"));
        }
        this->restore_failed_ = true;
        return true;
      default:
        this->reader_gave_up_();
        return true;
    }
  }
}

void St25dvPort::note_owed_() {
  // A dialogue that did not get to see the mailbox knows nothing new about it
  if (!this->found_known_) {
    return;
  }
  St25dvMailboxOwed owed = St25dvMailboxOwed::ST25DV_MAILBOX_OWED_NOTHING;
  if (this->found_enabled_) {
    if (this->mailbox_ != Mailbox::MAILBOX_ON || this->on_unverified_) {
      owed = St25dvMailboxOwed::ST25DV_MAILBOX_OWED_ENABLED;
    }
  } else if (this->mailbox_ != Mailbox::MAILBOX_OFF) {
    owed = St25dvMailboxOwed::ST25DV_MAILBOX_OWED_DISABLED;
  }
  this->tag_->owed = owed;
}

void St25dvPort::switch_mailbox_(Step step, uint32_t now) {
  this->mailbox_ = Mailbox::MAILBOX_UNKNOWN;
  this->enter_(step, now);
}

bool St25dvPort::busy() const { return !this->holds_session_ && this->reader_->session_active(); }

bool St25dvPort::begin(uint32_t now) {
  if (this->step_ != Step::STEP_IDLE || this->reader_->session_active()) {
    return false;
  }
  this->reader_usable_ = true;
  this->request_pending_ = false;
  this->found_known_ = false;
  this->mailbox_ = Mailbox::MAILBOX_UNKNOWN;
  this->on_unverified_ = false;
  this->recheck_ = false;
  this->restore_after_prepare_ = false;
  this->restore_failed_ = false;
  this->needs_reset_ = false;
  // Without a session the reader has failed: prepare() asks again until SESSION_TIMEOUT_MS ends the readout
  this->holds_session_ = this->reader_->begin_session();
  this->session_id_ = this->reader_->session_id();
  this->enter_(this->holds_session_ ? Step::STEP_SESSION_WAIT : Step::STEP_SESSION_BEGIN, now);
  return true;
}

WiredPrepareResult St25dvPort::prepare(uint32_t now) {
  if (this->step_ == Step::STEP_READY || this->step_ == Step::STEP_RESULT) {
    if (!this->holds_session_ || !this->reader_usable_) {
      return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_READER_FAILED, now);
    }
    if (this->recheck_) {
      // The tag, its supply and its mailbox may not be what they were
      this->recheck_ = false;
      this->enter_(Step::STEP_INVENTORY, now);
    } else if (this->needs_reset_ && this->mailbox_ != Mailbox::MAILBOX_OFF) {
      // Until the mailbox is emptied the tag refuses the next Write Message: for the watchdog time, or for good
      // without a watchdog. That goes for a mailbox the state of which is not known as well.
      this->switch_mailbox_(Step::STEP_DISABLE_MAILBOX, now);
    } else if (this->mailbox_ != Mailbox::MAILBOX_ON) {
      // Disabled behind the last datagram, which emptied it as well
      this->switch_mailbox_(Step::STEP_ENABLE_MAILBOX, now);
    } else {
      this->step_ = Step::STEP_READY;
      return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
    }
  }
  for (;;) {
    Outcome outcome = Outcome::OUTCOME_OK;
    uint8_t value = 0;
    std::array<uint8_t, UID_SIZE> uid;
    // Status if the tag does not answer the request of the step in time
    St25dvPortStatus silent = St25dvPortStatus::ST25DV_PORT_STATUS_TAG_SILENT;
    switch (this->step_) {
      case Step::STEP_SESSION_BEGIN:
        if (this->reader_->begin_session()) {
          this->holds_session_ = true;
          this->session_id_ = this->reader_->session_id();
          this->enter_(Step::STEP_SESSION_WAIT, now);
          continue;
        }
        if (now - this->step_start_ >= SESSION_TIMEOUT_MS) {
          return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_READER_NOT_READY, now);
        }
        return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
      case Step::STEP_SESSION_WAIT:
        // The result of the reader is the one of its field until the first request
        if (this->reader_->session_active() && this->session_lost_()) {
          return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_READER_FAILED, now);
        }
        switch (this->reader_->result()) {
          case PN5180Result::PN5180_RESULT_PENDING:
            return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
          case PN5180Result::PN5180_RESULT_OK:
            this->enter_(Step::STEP_INVENTORY, now);
            continue;
          case PN5180Result::PN5180_RESULT_FIELD_ERROR:
            return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_FIELD_ERROR, now);
          default:
            return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_READER_FAILED, now);
        }
      case Step::STEP_INVENTORY:
        // A tag whose meter talks to it does not answer an inventory, so one silence is not "no tag"
        outcome = this->request_(pn5180::protocol::ISO15693_INVENTORY, now);
        silent = St25dvPortStatus::ST25DV_PORT_STATUS_NO_TAG;
        break;
      case Step::STEP_READ_EH_CTRL:
        outcome = this->request_(read_dynamic_configuration(REGISTER_EH_CTRL_DYN), now);
        break;
      case Step::STEP_READ_MB_MODE:
        outcome = this->request_(read_configuration(REGISTER_MB_MODE), now);
        break;
      case Step::STEP_READ_MB_WDG:
        outcome = this->request_(read_configuration(REGISTER_MB_WDG), now);
        break;
      case Step::STEP_READ_MB_CTRL:
      case Step::STEP_VERIFY_MAILBOX:
        outcome = this->request_(read_dynamic_configuration(REGISTER_MB_CTRL_DYN), now);
        break;
      case Step::STEP_DISABLE_MAILBOX:
        outcome = this->request_(write_dynamic_configuration(REGISTER_MB_CTRL_DYN, 0x00), now);
        break;
      case Step::STEP_ENABLE_MAILBOX:
        outcome = this->request_(write_dynamic_configuration(REGISTER_MB_CTRL_DYN, MB_CTRL_MB_EN), now);
        // An error code instead of silence: the tag is there and refuses
        if (outcome == Outcome::OUTCOME_REFUSED && this->reader_->result() == PN5180Result::PN5180_RESULT_TAG_ERROR) {
          silent = St25dvPortStatus::ST25DV_PORT_STATUS_MAILBOX_NOT_ENABLED;
        }
        break;
      case Step::STEP_RESTORE_MAILBOX:
        if (!this->restore_after_prepare_) {
          return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_NOT_PREPARED, now);
        }
        if (!this->restore_(now)) {
          return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
        }
        this->step_ = Step::STEP_FAILED;
        return WiredPrepareResult::WIRED_PREPARE_RESULT_FAILED;
      case Step::STEP_FAILED:
        return WiredPrepareResult::WIRED_PREPARE_RESULT_FAILED;
      default:
        // Called without begin() or while a datagram is under way
        return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_NOT_PREPARED, now);
    }
    switch (outcome) {
      case Outcome::OUTCOME_WAITING:
        return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
      case Outcome::OUTCOME_READER_ERROR:
        return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_READER_FAILED, now);
      case Outcome::OUTCOME_REFUSED:
        // An error code instead of silence: the tag is there
        if (silent == St25dvPortStatus::ST25DV_PORT_STATUS_TAG_SILENT &&
            this->reader_->result() == PN5180Result::PN5180_RESULT_TAG_ERROR) {
          silent = St25dvPortStatus::ST25DV_PORT_STATUS_TAG_REFUSES;
        }
        return this->again_(silent, now);
      case Outcome::OUTCOME_OK:
        break;
    }
    switch (this->step_) {
      case Step::STEP_INVENTORY:
        if (!pn5180::protocol::inventory_uid(this->reader_->response(), uid)) {
          return this->again_(silent, now);
        }
        if (uid != this->uid_) {
          // Another tag than this port saw last: nothing is known about it. What the mailbox of the one before is
          // owed stays remembered until the mailbox of another tag is read.
          this->note_owed_();
          this->uid_ = uid;
          this->configuration_known_ = false;
          this->found_known_ = false;
        }
        this->product_ = product(this->uid_);
        if (this->product_ == Product::PRODUCT_NOT_ST) {
          return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_NOT_AN_ST_TAG, now);
        }
        if (this->product_ == Product::PRODUCT_OTHER) {
          ESP_LOGW(TAG, "Wired NFC: product code 0x%02X is no known ST25DV, trying anyway", this->uid_[2]);
        }
        this->enter_(Step::STEP_READ_EH_CTRL, now);
        continue;
      case Step::STEP_READ_EH_CTRL:
        if (!this->register_(value)) {
          return this->again_(silent, now);
        }
        ESP_LOGV(TAG, "Wired NFC: EH_CTRL_Dyn=0x%02X", value);
        if ((value & EH_CTRL_VCC_ON) == 0) {
          return this->again_(St25dvPortStatus::ST25DV_PORT_STATUS_NO_SUPPLY, now);
        }
        this->enter_(this->configuration_known_ ? Step::STEP_READ_MB_CTRL : Step::STEP_READ_MB_MODE, now);
        continue;
      case Step::STEP_READ_MB_MODE:
        if (!this->register_(value)) {
          return this->again_(silent, now);
        }
        this->configuration_ = configuration_kc(value);
        if (!this->configuration_.authorized) {
          return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_MAILBOX_NOT_AUTHORIZED, now);
        }
        // Only the KC variants have the watchdog in the same register
        if (this->product_ != Product::PRODUCT_ST25DV_KC) {
          this->enter_(Step::STEP_READ_MB_WDG, now);
          continue;
        }
        break;
      case Step::STEP_READ_MB_WDG:
        if (!this->register_(value)) {
          return this->again_(silent, now);
        }
        this->configuration_ = configuration_k(MB_MODE_AUTHORIZED, value);
        break;
      case Step::STEP_READ_MB_CTRL:
        if (!this->register_(value)) {
          return this->again_(silent, now);
        }
        this->note_mb_ctrl_(value);
        this->mailbox_ = (value & MB_CTRL_MB_EN) != 0 ? Mailbox::MAILBOX_ON : Mailbox::MAILBOX_OFF;
        if (!this->found_known_) {
          if (this->tag_->uid != this->uid_) {
            // Nothing was left behind on this tag
            this->tag_->uid = this->uid_;
            this->tag_->generation++;
            this->tag_->owed = St25dvMailboxOwed::ST25DV_MAILBOX_OWED_NOTHING;
          }
          // What an earlier dialogue could not put back still is what the mailbox was found as
          this->found_enabled_ = this->tag_->owed == St25dvMailboxOwed::ST25DV_MAILBOX_OWED_NOTHING
                                     ? this->mailbox_ == Mailbox::MAILBOX_ON
                                     : this->tag_->owed == St25dvMailboxOwed::ST25DV_MAILBOX_OWED_ENABLED;
          this->found_known_ = true;
        }
        if (mailbox_free(value)) {
          this->needs_reset_ = false;
          this->step_ = Step::STEP_READY;
          return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
        }
        if (this->mailbox_ == Mailbox::MAILBOX_ON) {
          ESP_LOGD(TAG, "Wired NFC: emptying the mailbox, an old mailbox message waits");
          this->switch_mailbox_(Step::STEP_DISABLE_MAILBOX, now);
        } else {
          this->switch_mailbox_(Step::STEP_ENABLE_MAILBOX, now);
        }
        continue;
      case Step::STEP_DISABLE_MAILBOX:
        this->mailbox_ = Mailbox::MAILBOX_OFF;
        this->needs_reset_ = false;
        this->switch_mailbox_(Step::STEP_ENABLE_MAILBOX, now);
        continue;
      case Step::STEP_ENABLE_MAILBOX:
        this->enter_(Step::STEP_VERIFY_MAILBOX, now);
        continue;
      case Step::STEP_VERIFY_MAILBOX:
        if (!this->register_(value)) {
          return this->again_(silent, now);
        }
        this->note_mb_ctrl_(value);
        if ((value & MB_CTRL_MB_EN) == 0) {
          this->mailbox_ = Mailbox::MAILBOX_OFF;
          return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_MAILBOX_NOT_ENABLED, now);
        }
        this->mailbox_ = Mailbox::MAILBOX_ON;
        this->needs_reset_ = false;
        this->step_ = Step::STEP_READY;
        return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
      default:
        return this->fail_(St25dvPortStatus::ST25DV_PORT_STATUS_NOT_PREPARED, now);
    }
    // The static registers are read
    this->configuration_known_ = true;
    ESP_LOGD(
        TAG, "Wired NFC: tag %s, mailbox authorized, watchdog %ums (0: none)",
        this->product_ == Product::PRODUCT_ST25DV_KC ? LOG_STR_LITERAL("ST25DVxxKC") : LOG_STR_LITERAL("ST25DVxxK"),
        static_cast<unsigned>(watchdog_ms(this->configuration_.watchdog)));
    this->enter_(Step::STEP_READ_MB_CTRL, now);
  }
}

void St25dvPort::send(std::span<const uint8_t> datagram, size_t max_response_size, uint32_t now) {
  // The mailbox hands over the whole answer at once, whatever its size
  this->datagram_ = wired_datagram_codec::Datagram{};
  this->raw_size_ = 0;
  this->mb_ctrl_seen_ = false;
  this->request_missed_ = false;
  this->answer_seen_ = false;
  this->delivered_ = false;
  if (this->step_ != Step::STEP_READY) {
    this->result_ = WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID;
    return;
  }
  const size_t size = write_message(datagram, this->buffer_);
  if (size == 0) {
    this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID,
                  St25dvPortStatus::ST25DV_PORT_STATUS_DATAGRAM_TOO_LARGE, now);
    return;
  }
  this->write_size_ = static_cast<uint16_t>(size);
  this->result_ = WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
  this->enter_(Step::STEP_WRITE_MESSAGE, now);
  if (!this->holds_session_ || !this->reader_usable_ || this->session_lost_() ||
      !this->reader_->transceive({this->buffer_.data(), size})) {
    this->reader_lost_();
    return;
  }
  this->request_pending_ = true;
  // Not if the reader failed before it sent anything
  this->delivered_ = this->reader_->request_sent();
}

// The result of a datagram. The mailbox is put back as it was found first; receive() reports the result after that.
WiredReceiveResult St25dvPort::finish_(WiredReceiveResult result, St25dvPortStatus status, uint32_t now) {
  if (status == St25dvPortStatus::ST25DV_PORT_STATUS_WRITE_REFUSED ||
      status == St25dvPortStatus::ST25DV_PORT_STATUS_WRITE_UNCONFIRMED) {
    ESP_LOGW(TAG, "Wired NFC: %s (MB_CTRL_Dyn=0x%02X)", LOG_STR_ARG(status_to_str(status)), this->last_mb_ctrl_);
  } else if (result != WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM) {
    ESP_LOGD(TAG, "Wired NFC: %s (MB_CTRL_Dyn=0x%02X)", LOG_STR_ARG(status_to_str(status)), this->last_mb_ctrl_);
  }
  // Proof that the meter did not get it: the tag refused every Write Message, or the watchdog took the request
  // out of the mailbox. A request that was still waiting at the last poll that got through is no proof, the meter
  // may have fetched it since.
  if (status == St25dvPortStatus::ST25DV_PORT_STATUS_WRITE_REFUSED || this->request_missed_) {
    this->delivered_ = false;
  }
  this->result_ = result;
  // The mailbox may still hold the request or a late answer, unless nothing went to the tag or the mailbox was
  // seen disabled, which empties it
  this->needs_reset_ = result != WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM &&
                       status != St25dvPortStatus::ST25DV_PORT_STATUS_DATAGRAM_TOO_LARGE &&
                       status != St25dvPortStatus::ST25DV_PORT_STATUS_MAILBOX_DISABLED;
  if (this->restore_write_needed_() >= 0) {
    this->restore_after_prepare_ = false;
    this->enter_(Step::STEP_RESTORE_MAILBOX, now);
    return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
  }
  this->step_ = Step::STEP_RESULT;
  return result;
}

WiredReceiveResult St25dvPort::reader_lost_() {
  ESP_LOGW(TAG, "Wired NFC: %s", LOG_STR_ARG(status_to_str(St25dvPortStatus::ST25DV_PORT_STATUS_READER_FAILED)));
  this->result_ = WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE;
  this->step_ = Step::STEP_FAILED;
  this->reader_gave_up_();
  this->configuration_known_ = false;
  return this->result_;
}

WiredReceiveResult St25dvPort::response_timeout_(uint32_t now) {
  if (this->answer_seen_) {
    return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_INCOMPLETE,
                         St25dvPortStatus::ST25DV_PORT_STATUS_ANSWER_UNREADABLE, now);
  }
  St25dvPortStatus status = St25dvPortStatus::ST25DV_PORT_STATUS_NOT_ANSWERED;
  if (!this->mb_ctrl_seen_) {
    status = St25dvPortStatus::ST25DV_PORT_STATUS_TAG_SILENT;
  } else if (this->request_missed_ || (this->last_mb_ctrl_ & MB_CTRL_RF_PUT_MSG) != 0) {
    status = St25dvPortStatus::ST25DV_PORT_STATUS_REQUEST_NOT_FETCHED;
  }
  return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE, status, now);
}

WiredReceiveResult St25dvPort::take_mailbox_message_(uint32_t now) {
  const std::span<const uint8_t> mailbox_message = this->reader_->response();
  if (mailbox_message.empty() || mailbox_message.size() > MAX_MAILBOX_MESSAGE_SIZE) {
    return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID,
                         St25dvPortStatus::ST25DV_PORT_STATUS_ANSWER_INVALID, now);
  }
  std::copy(mailbox_message.begin(), mailbox_message.end(), this->buffer_.begin());
  const auto size = static_cast<uint16_t>(mailbox_message.size());
  this->raw_size_ = size;
  // The mailbox message is complete, so the datagram is parsed in one go
  switch (wired_datagram_codec::parse_datagram(this->buffer_.data(), size, &this->datagram_)) {
    case wired_datagram_codec::ParseResult::PARSE_RESULT_DATAGRAM:
      break;
    case wired_datagram_codec::ParseResult::PARSE_RESULT_INCOMPLETE:
      this->datagram_ = wired_datagram_codec::Datagram{};
      return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_INCOMPLETE,
                           St25dvPortStatus::ST25DV_PORT_STATUS_ANSWER_TRUNCATED, now);
    case wired_datagram_codec::ParseResult::PARSE_RESULT_INVALID:
      this->datagram_ = wired_datagram_codec::Datagram{};
      return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID,
                           St25dvPortStatus::ST25DV_PORT_STATUS_ANSWER_INVALID, now);
  }
  // What follows the datagram is padding of the meter
  this->raw_size_ = static_cast<uint16_t>(this->datagram_.size);
  if (size > this->raw_size_) {
    ESP_LOGV(TAG, "Wired NFC: %u padding byte(s) behind the datagram, first 0x%02X",
             static_cast<unsigned>(size - this->raw_size_), this->buffer_[this->raw_size_]);
  }
  return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM, St25dvPortStatus::ST25DV_PORT_STATUS_OK, now);
}

WiredReceiveResult St25dvPort::receive(uint32_t now) {
  for (;;) {
    Outcome outcome;
    switch (this->step_) {
      case Step::STEP_WRITE_MESSAGE:
        // The request is still in the buffer when it has to go out again
        outcome = this->request_({this->buffer_.data(), this->write_size_}, now);
        break;
      case Step::STEP_POLL_MB_CTRL:
        if (!this->request_pending_ && now - this->write_done_ >= RESPONSE_TIMEOUT_MS) {
          return this->response_timeout_(now);
        }
        outcome = this->request_(read_dynamic_configuration(REGISTER_MB_CTRL_DYN), now);
        break;
      case Step::STEP_READ_MESSAGE:
        outcome = this->request_(read_message(), now);
        break;
      case Step::STEP_RESTORE_MAILBOX:
        if (this->restore_after_prepare_) {
          return this->result_;
        }
        if (!this->restore_(now)) {
          return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
        }
        this->step_ = Step::STEP_RESULT;
        return this->result_;
      default:
        return this->result_;
    }
    if (outcome == Outcome::OUTCOME_WAITING) {
      return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
    }
    if (outcome == Outcome::OUTCOME_READER_ERROR) {
      return this->reader_lost_();
    }
    switch (this->step_) {
      case Step::STEP_WRITE_MESSAGE:
        if (outcome == Outcome::OUTCOME_REFUSED) {
          // With an error code the tag says that it did not take the mailbox message, as it does while the meter
          // talks to it: sending it again cannot put it there twice. Silence does not say that.
          const bool refused = this->reader_->result() == PN5180Result::PN5180_RESULT_TAG_ERROR;
          if (refused && !this->step_timed_out_(now)) {
            this->not_before_ = now + POLL_INTERVAL_MS;
            return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
          }
          // Nothing reached the meter, or nothing is known
          return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE,
                               refused ? St25dvPortStatus::ST25DV_PORT_STATUS_WRITE_REFUSED
                                       : St25dvPortStatus::ST25DV_PORT_STATUS_WRITE_UNCONFIRMED,
                               now);
        }
        this->write_done_ = now;
        this->enter_(Step::STEP_POLL_MB_CTRL, now);
        this->not_before_ = now + POLL_INTERVAL_MS;
        return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
      case Step::STEP_POLL_MB_CTRL: {
        uint8_t mb_ctrl = 0;
        // Silence and an error code are what the tag gives while the meter talks to it
        if (outcome == Outcome::OUTCOME_OK && this->register_(mb_ctrl)) {
          this->note_mb_ctrl_(mb_ctrl);
          if ((mb_ctrl & MB_CTRL_MB_EN) == 0) {
            // By the meter, or its supply went away: the request went with the mailbox, fetched or not
            this->mailbox_ = Mailbox::MAILBOX_OFF;
            return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE,
                                 St25dvPortStatus::ST25DV_PORT_STATUS_MAILBOX_DISABLED, now);
          }
          // The flag of a waiting answer may be gone although the answer is still in the mailbox: after a read
          // that failed on the way back, and when the watchdog ran out. The mailbox message is the one of the
          // meter then. The mailbox was emptied before Write Message, so it is taken as the answer to this
          // request: a meter answers one request before it fetches the next.
          if ((mb_ctrl & (MB_CTRL_HOST_PUT_MSG | MB_CTRL_HOST_CURRENT_MSG)) != 0) {
            if (this->request_missed_) {
              // The watchdog took this request before the meter fetched it, which freed the mailbox for the answer
              // to an earlier one
              ESP_LOGD(TAG, "Wired NFC: mailbox message of the meter left unread: this request ran out unfetched");
              return this->finish_(WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE,
                                   St25dvPortStatus::ST25DV_PORT_STATUS_REQUEST_NOT_FETCHED, now);
            }
            this->answer_seen_ = true;
            this->enter_(Step::STEP_READ_MESSAGE, now);
            continue;
          }
        }
        this->not_before_ = now + POLL_INTERVAL_MS;
        return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
      }
      default:
        if (outcome == Outcome::OUTCOME_REFUSED) {
          this->enter_(Step::STEP_POLL_MB_CTRL, now);
          this->not_before_ = now + POLL_INTERVAL_MS;
          return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
        }
        return this->take_mailbox_message_(now);
    }
  }
}

// The mailbox has no line on which an answer could still be on its way
bool St25dvPort::answer_time_elapsed(uint32_t now) {
  return this->step_ != Step::STEP_WRITE_MESSAGE && this->step_ != Step::STEP_POLL_MB_CTRL &&
         this->step_ != Step::STEP_READ_MESSAGE && this->step_ != Step::STEP_RESTORE_MAILBOX;
}

void St25dvPort::release() {
  if (this->step_ == Step::STEP_IDLE) {
    return;
  }
  if (this->restore_write_needed_() >= 0 && !this->restore_failed_) {
    ESP_LOGD(TAG, "Wired NFC: the mailbox is not as it was found, the dialogue ended before that");
  }
  this->note_owed_();
  if (this->holds_session_ && !this->session_lost_()) {
    this->reader_->end_session();
  }
  this->holds_session_ = false;
  this->request_pending_ = false;
  this->step_ = Step::STEP_IDLE;
}

}  // namespace esphome::mbus
#endif  // USE_MBUS_WIRED_ST25DV
