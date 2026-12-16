#pragma once

#include "esphome/core/defines.h"

#ifdef USE_MBUS_WIRED_ST25DV
#include "esphome/components/pn5180/pn5180.h"

#include "st25dv_mailbox_codec.h"
#include "wired_datagram_codec.h"
#include "wired_port.h"

#include <array>
#include <span>

namespace esphome::mbus {

// Why the port is where it is, for its messages
enum class St25dvPortStatus : uint8_t {
  ST25DV_PORT_STATUS_OK,
  ST25DV_PORT_STATUS_READER_NOT_READY,
  ST25DV_PORT_STATUS_READER_FAILED,
  ST25DV_PORT_STATUS_FIELD_ERROR,
  ST25DV_PORT_STATUS_NO_TAG,
  ST25DV_PORT_STATUS_NOT_AN_ST_TAG,
  ST25DV_PORT_STATUS_TAG_SILENT,
  ST25DV_PORT_STATUS_TAG_REFUSES,
  ST25DV_PORT_STATUS_NO_SUPPLY,
  ST25DV_PORT_STATUS_MAILBOX_NOT_AUTHORIZED,
  ST25DV_PORT_STATUS_MAILBOX_NOT_ENABLED,
  ST25DV_PORT_STATUS_NOT_PREPARED,
  ST25DV_PORT_STATUS_DATAGRAM_TOO_LARGE,
  ST25DV_PORT_STATUS_WRITE_REFUSED,
  // No acknowledge of Write Message: the mailbox may or may not hold the request
  ST25DV_PORT_STATUS_WRITE_UNCONFIRMED,
  // The mailbox was disabled under the request: by the meter, or because the supply went away
  ST25DV_PORT_STATUS_MAILBOX_DISABLED,
  // The meter did not take the request out of the mailbox
  ST25DV_PORT_STATUS_REQUEST_NOT_FETCHED,
  // The meter took the request and put no answer
  ST25DV_PORT_STATUS_NOT_ANSWERED,
  // The meter put an answer and it could not be read
  ST25DV_PORT_STATUS_ANSWER_UNREADABLE,
  ST25DV_PORT_STATUS_ANSWER_TRUNCATED,
  ST25DV_PORT_STATUS_ANSWER_INVALID,
};

// What a dialogue left a mailbox as that it found otherwise and could not put back
enum class St25dvMailboxOwed : uint8_t {
  ST25DV_MAILBOX_OWED_NOTHING,
  ST25DV_MAILBOX_OWED_ENABLED,
  ST25DV_MAILBOX_OWED_DISABLED,
};

// What is remembered about a tag between dialogues, for all ports of its reader. The UID is the one of the tag the
// mailbox of which was read last.
struct St25dvTag {
  std::array<uint8_t, st25dv_mailbox_codec::UID_SIZE> uid{};
  // Counts the changes of uid
  uint8_t generation{0};
  St25dvMailboxOwed owed{St25dvMailboxOwed::ST25DV_MAILBOX_OWED_NOTHING};
};

// Port of the wired link layer to a meter with an ST25DV tag: the reader writes the datagram into the mailbox of
// the tag, the meter fetches it and puts its answer there. One tag belongs to one meter, so there is no bus and
// no time that follows from a baud rate. The mailbox is left as it was found: a port that had to enable it
// disables it again behind every datagram, because nothing can be written to the memory of the tag while it is
// enabled, also not by the meter. What could not be put back is remembered for the next dialogue with the tag.
class St25dvPort final : public WiredPort {
 public:
  St25dvPort(pn5180::PN5180 *reader, St25dvTag *tag) : reader_(reader), tag_(tag) {}

  bool busy() const override;
  bool begin(uint32_t now) override;
  WiredPrepareResult prepare(uint32_t now) override;
  void send(std::span<const uint8_t> datagram, size_t max_response_size, uint32_t now) override;
  WiredReceiveResult receive(uint32_t now) override;
  const wired_datagram_codec::Datagram &datagram() const override { return this->datagram_; }
  std::span<const uint8_t> raw() const override { return {this->buffer_.data(), this->raw_size_}; }
  bool delivered() const override { return this->delivered_; }
  uint8_t meter_generation() const override { return this->tag_->generation; }
  bool answer_time_elapsed(uint32_t now) override;
  // One meter sits behind one tag: no other datagram can be on its way
  bool idle_time_elapsed(uint32_t now) override { return true; }
  WiredQuietResult quiet(uint32_t now) override { return WiredQuietResult::WIRED_QUIET_RESULT_QUIET; }
  void invalidate() override {
    this->configuration_known_ = false;
    this->recheck_ = true;
  }
  void release() override;
  size_t max_datagram_size() const override { return st25dv_mailbox_codec::MAX_MAILBOX_MESSAGE_SIZE; }
  void dump_config() override;

 protected:
  // Longest wait for the reader to give out a session
  static constexpr uint32_t SESSION_TIMEOUT_MS = 500;
  // Longest time one step is repeated while the tag stays silent, refuses or is not supplied yet. The tag does
  // the first two while the meter talks to it.
  static constexpr uint32_t STEP_TIMEOUT_MS = 200;
  // Distance between two requests while waiting: asking faster keeps the meter away from the tag
  static constexpr uint32_t POLL_INTERVAL_MS = 20;
  // Longest wait for the answer of the meter, from the acknowledge of Write Message
  static constexpr uint32_t RESPONSE_TIMEOUT_MS = 1000;

  enum class Step : uint8_t {
    STEP_IDLE,
    STEP_SESSION_BEGIN,
    STEP_SESSION_WAIT,
    STEP_INVENTORY,
    STEP_READ_EH_CTRL,
    STEP_READ_MB_MODE,
    STEP_READ_MB_WDG,
    STEP_READ_MB_CTRL,
    STEP_DISABLE_MAILBOX,
    STEP_ENABLE_MAILBOX,
    STEP_VERIFY_MAILBOX,
    STEP_READY,
    STEP_WRITE_MESSAGE,
    STEP_POLL_MB_CTRL,
    STEP_READ_MESSAGE,
    // Putting the mailbox back as it was found; the result of the datagram or of the preparation is reported
    // after it
    STEP_RESTORE_MAILBOX,
    STEP_RESULT,
    STEP_FAILED,
  };

  enum class Outcome : uint8_t {
    OUTCOME_WAITING,
    OUTCOME_OK,
    // No answer, a damaged one or an error code: worth another try
    OUTCOME_REFUSED,
    // The reader gave up
    OUTCOME_READER_ERROR,
  };

  void enter_(Step step, uint32_t now);
  bool step_timed_out_(uint32_t now) const { return now - this->step_start_ >= STEP_TIMEOUT_MS; }
  bool pause_over_(uint32_t now) const { return static_cast<int32_t>(now - this->not_before_) >= 0; }
  // Sends the request of the current step unless it is under way, and says how it ended
  Outcome request_(std::span<const uint8_t> request, uint32_t now);
  Outcome outcome_();
  bool register_(uint8_t &value) const;
  // The reader ended the session of this port, and another port may hold the next one
  bool session_lost_() const;
  void reader_gave_up_();
  // The step did not get its answer: again after a pause, or failed with the given status once its time is up
  WiredPrepareResult again_(St25dvPortStatus status, uint32_t now);
  WiredPrepareResult fail_(St25dvPortStatus status, uint32_t now);
  WiredReceiveResult finish_(WiredReceiveResult result, St25dvPortStatus status, uint32_t now);
  WiredReceiveResult reader_lost_();
  WiredReceiveResult response_timeout_(uint32_t now);
  WiredReceiveResult take_mailbox_message_(uint32_t now);
  void note_mb_ctrl_(uint8_t mb_ctrl);
  // What to write to MB_EN to leave the mailbox as it was found, -1 for nothing
  int8_t restore_write_needed_() const;
  // The mailbox was enabled again and MB_EN has to be read to know that it is
  bool restore_verify_needed_() const;
  // Remembers for the tag what the mailbox is still owed
  void note_owed_();
  // True once the mailbox is as it was found, or cannot be put back
  bool restore_(uint32_t now);
  // Enters a step that writes MB_EN: until the tag acknowledges, the state of the mailbox is not known
  void switch_mailbox_(Step step, uint32_t now);

  // What this port believes MB_EN to be
  enum class Mailbox : uint8_t {
    MAILBOX_UNKNOWN,
    MAILBOX_ON,
    MAILBOX_OFF,
  };

  // In restore_write_: read MB_CTRL_Dyn instead of writing it
  static constexpr uint8_t RESTORE_VERIFY = 0xFF;

  pn5180::PN5180 *reader_;
  // Shared with the other ports of the reader
  St25dvTag *tag_;
  // The Write Message request while it is sent, then the mailbox message of the meter
  std::array<uint8_t, st25dv_mailbox_codec::MAX_WRITE_MESSAGE_SIZE> buffer_{};
  wired_datagram_codec::Datagram datagram_{};
  // The tag of the last search of this port, which configuration_ belongs to
  std::array<uint8_t, st25dv_mailbox_codec::UID_SIZE> uid_{};
  uint32_t step_start_{0};
  uint32_t not_before_{0};
  uint32_t write_done_{0};
  // The datagram without the padding behind it; the whole mailbox message if it is no valid datagram
  uint16_t raw_size_{0};
  uint16_t write_size_{0};
  st25dv_mailbox_codec::MailboxConfiguration configuration_{};
  st25dv_mailbox_codec::Product product_{st25dv_mailbox_codec::Product::PRODUCT_NOT_ST};
  Step step_{Step::STEP_IDLE};
  WiredReceiveResult result_{WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE};
  uint8_t last_mb_ctrl_{0};
  uint8_t session_id_{0};
  uint8_t restore_write_{0};
  Mailbox mailbox_{Mailbox::MAILBOX_UNKNOWN};
  bool holds_session_ : 1 {false};
  // False once the reader gave up: nothing more can be sent to the tag in this dialogue
  bool reader_usable_ : 1 {true};
  bool request_pending_ : 1 {false};
  bool configuration_known_ : 1 {false};
  // MB_CTRL_Dyn was read in this dialogue, so found_enabled_ holds
  bool found_known_ : 1 {false};
  // What the mailbox was found as and is left as: by this dialogue, or by an earlier one that could not put it back
  bool found_enabled_ : 1 {false};
  // The request to enable the mailbox again was acknowledged, MB_EN not read since
  bool on_unverified_ : 1 {false};
  // The next prepare() starts over at the search for the tag
  bool recheck_ : 1 {false};
  // What RESTORE_MAILBOX leads to: the failure of prepare() instead of the result of receive()
  bool restore_after_prepare_ : 1 {false};
  // An attempt to put the mailbox back did not get through, which was logged
  bool restore_failed_ : 1 {false};
  // The mailbox may still hold the request or a late answer: empty it before the next datagram
  bool needs_reset_ : 1 {false};
  bool mb_ctrl_seen_ : 1 {false};
  bool request_missed_ : 1 {false};
  bool answer_seen_ : 1 {false};
  // False if the meter cannot have got the last request: not written, or left unfetched
  bool delivered_ : 1 {true};
};

}  // namespace esphome::mbus
#endif
