#include "mbus.h"

#include "esphome/core/log.h"

#ifdef USE_MBUS_WIRED
#include "wired_datagram_codec.h"

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"

#include <algorithm>
#endif

// Wired link layer: bus reset, secondary selection, request and response with their repetitions. The way to the
// meter is a WiredPort. application.cpp handles CI dispatch, transport layer headers, decryption and records.
namespace esphome::mbus {

ESPHOME_LOG_TAG(TAG, "mbus");

#ifdef USE_MBUS_WIRED

// Hands a valid RSP_UD to the application layer
void MBusComponent::handle_wired_link_datagram_(const wired_datagram_codec::Datagram &datagram,
                                                MBusApplicationResult *out) {
  this->more_records_follow_ = false;
  MBusUserData user_data;
  user_data.ci = datagram.ci;
  user_data.data = datagram.data;
  user_data.length = datagram.data_length;
  this->handle_user_data_(user_data, out);
}

// SND_NKE to a primary address is repeated up to two times if the acknowledge is missing (EN 1434-3:2008,
// Annex D.2.1). Address 253 gets two, each with the time for an acknowledge, and the readout goes on whether
// one came or not: only a meter that is still selected answers there (EN 13757-7:2018, 8.4).
static constexpr uint8_t MBUS_WIRED_NKE_MAX_PRIMARY = 3;
static constexpr uint8_t MBUS_WIRED_NKE_COUNT_SELECTED = 2;
// Longest wait for a quiet line: more than the longest datagram takes at 300 baud
static constexpr uint32_t MBUS_WIRED_MAX_QUIET_WAIT_MS = 15000;

void MBusComponent::send_wired_(const uint8_t *data, size_t size, size_t max_response_size, uint32_t now) {
  this->wired_datagram_reported_ = false;
  this->wired_port_->send(std::span<const uint8_t>(data, size), max_response_size, now);
}

bool MBusComponent::wired_prepare_(uint32_t now) {
  switch (this->wired_port_->prepare(now)) {
    case WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING:
      return false;
    case WiredPrepareResult::WIRED_PREPARE_RESULT_FAILED:
      this->finish_wired_dialogue_(MBusResult::MBUS_RESULT_NOT_READY);
      return false;
    case WiredPrepareResult::WIRED_PREPARE_RESULT_READY:
      break;
  }
  // A dialogue is with one meter. If the port finds another one for a later datagram or a repetition (NFC: the
  // tag was changed), nothing more is sent: the command or the request was meant for the first.
  const uint8_t generation = this->wired_port_->meter_generation();
  if (!this->wired_meter_bound_) {
    this->wired_meter_bound_ = true;
    this->wired_meter_generation_ = generation;
  } else if (generation != this->wired_meter_generation_) {
    ESP_LOGW(TAG, "Wired link: failed, another meter than at the start of the dialogue");
    this->finish_wired_dialogue_(MBusResult::MBUS_RESULT_NO_RESPONSE);
    return false;
  }
  return true;
}

// The FCB bits belong to one meter. Another one behind the port starts like after SND_NKE: nothing is known about
// its "last FCB" bits.
void MBusComponent::wired_sync_fcb_() {
  const uint8_t generation = this->wired_port_->meter_generation();
  if (generation == this->wired_fcb_->generation) {
    return;
  }
  // A selection that an earlier meter of the port acknowledged says nothing about this one
  if (this->wired_bus_ != nullptr && this->wired_bus_->selected != nullptr &&
      (this->wired_bus_->selected == this->wired_fcb_ || this->wired_bus_->selected->generation != generation)) {
    this->wired_bus_->selected = nullptr;
  }
  *this->wired_fcb_ = MBusWiredFcb{};
  this->wired_fcb_->generation = generation;
}

// SND_NKE clears the "last FCB" bits of the meter (EN 13757-2:2018, 5.7.7). The datagrams after it carry a set FCB,
// so the meter cannot take them for repetitions. The bits follow only if the meter got the SND_NKE: without an
// acknowledge that is assumed for a primary address unless the port knows better. At address 253 only the meter
// that is selected listens and acknowledges (EN 13757-7:2018, 8.4), and that is the one selected last on this
// bus, by whichever instance: its bits are reset, and without an answer none are. An answer that is damaged or no
// acknowledge still shows that a meter was selected and took the SND_NKE.
void MBusComponent::wired_note_nke_(bool acknowledged, bool answered) {
  MBusWiredFcb *fcb = this->wired_fcb_;
  if (this->wired_address_ == wired_datagram_codec::ADDRESS_SELECTED) {
    if (!answered) {
      return;
    }
    // Not known after boot and after a selection without an acknowledge: then the meter of this instance is the
    // best guess
    if (this->wired_bus_->selected != nullptr) {
      fcb = this->wired_bus_->selected;
    }
    // The SND_NKE ended the selection
    this->wired_bus_->selected = nullptr;
  } else if (!acknowledged && !this->wired_port_->delivered()) {
    return;
  }
  fcb->req = true;
  fcb->snd = true;
  fcb->snd_uncertain = false;
  fcb->req_unknown = false;
  fcb->snd_unknown = false;
}

// The meter answered: the next datagram of this direction is a new one
void MBusComponent::wired_next_fcb_() {
  if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_UD) {
    this->wired_fcb_->snd = !this->wired_fcb_->snd;
    this->wired_fcb_->snd_uncertain = false;
    this->wired_fcb_->snd_unknown = false;
  } else if (this->wired_operation_ != MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_NKE) {
    this->wired_fcb_->req = !this->wired_fcb_->req;
    this->wired_fcb_->req_unknown = false;
  }
}

// The one place that puts the control field of a short datagram together
void MBusComponent::send_wired_short_(uint8_t control, size_t max_response_size, uint32_t now) {
  this->wired_sync_fcb_();
  if (control == wired_datagram_codec::CONTROL_REQ_UD2) {
    control = wired_datagram_codec::control_with_fcb(control, this->wired_fcb_->req);
  }
  const auto datagram = wired_datagram_codec::build_short_datagram(control, this->wired_address_);
  this->send_wired_(datagram.data(), datagram.size(), max_response_size, now);
}

// A datagram that is repeated if its answer is missing or invalid, by default up to two times (EN 1434-3:2008,
// Annex D.2.1). The repetition is the same datagram, with the same FCB.
void MBusComponent::wired_begin_datagram_(MBusWiredState send_state, uint8_t attempts) {
  this->wired_attempts_left_ = attempts;
  this->wired_retry_state_ = send_state;
}

void MBusComponent::report_wired_datagram_(MBusResult result, uint8_t ci, std::span<const uint8_t> data) {
  if (this->wired_datagram_reported_) {
    return;
  }
  this->wired_datagram_reported_ = true;
  this->report_received_(result, ci, this->wired_port_->raw(), data, MBusReceiveMeta{});
}

void MBusComponent::report_wired_link_datagram_() {
  const wired_datagram_codec::Datagram &datagram = this->wired_port_->datagram();
  if (datagram.type == wired_datagram_codec::DatagramType::DATAGRAM_TYPE_ACK) {
    this->report_wired_datagram_(MBusResult::MBUS_RESULT_ACK, 0, {});
  } else {
    this->report_wired_datagram_(MBusResult::MBUS_RESULT_INVALID_RESPONSE, datagram.ci, {});
  }
}

bool MBusComponent::wired_records_expected_() const {
  return this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_READOUT ||
         (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_REQUEST_UD2 && this->wired_parse_records_);
}

void MBusComponent::retry_wired_(const LogString *reason, MBusResult result, bool log_bytes) {
  const std::span<const uint8_t> raw = this->wired_port_->raw();
  if (log_bytes && !raw.empty()) {
    const size_t size = std::min(raw.size(), MBUS_MAX_LOG_BYTES);
    char hex[format_hex_pretty_size(MBUS_MAX_LOG_BYTES)];
    ESP_LOGD(TAG, "Wired link: %s, bytes=%u %s", LOG_STR_ARG(reason), static_cast<unsigned>(raw.size()),
             format_hex_pretty_to(hex, raw.data(), size));
  } else {
    ESP_LOGD(TAG, "Wired link: %s", LOG_STR_ARG(reason));
  }
  this->wired_failure_reason_ = reason;
  this->wired_failure_result_ = result;
  // A meter that does not answer may have fallen asleep. A missing acknowledge of SND_NKE says nothing: some
  // meters never acknowledge it at the test address.
  const bool nke = this->wired_state_ == MBusWiredState::MBUS_WIRED_STATE_WAIT_DATAGRAM &&
                   this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_NKE;
  if (result == MBusResult::MBUS_RESULT_NO_RESPONSE && !nke) {
    this->wired_port_->invalidate();
  }
  // A meter may still be sending: the next attempt starts when the line has been quiet for one answer time
  this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_QUIET;
  this->wired_quiet_start_ = App.get_loop_component_start_time();
}

// Ends the dialogue and reports it. The callback may start the next datagram, so the port is released first and
// nothing touches the state after the callback; the answer stays in the port until then.
void MBusComponent::finish_wired_dialogue_(MBusResult result, const MBusApplicationResult *app_result) {
  const mbus_response_callback_t callback = this->wired_callback_;
  void *context = this->wired_callback_context_;
  this->wired_callback_ = nullptr;
  this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_IDLE;
  this->wired_port_->release();
  if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_READOUT) {
    if (result == MBusResult::MBUS_RESULT_OK) {
      this->status_clear_warning();
    } else {
      this->status_set_warning();
    }
    return;
  }
  if (callback == nullptr) {
    return;
  }
  MBusResponse response;
  // An acknowledge or an answer the application layer has seen is still in the port
  if (app_result != nullptr || result == MBusResult::MBUS_RESULT_ACK) {
    response.x = this->wired_port_->raw();
  }
  if (app_result != nullptr) {
    response.ci = app_result->ci;
    response.data = app_result->data;
  }
  callback(context, result, response);
}

// A line that never gets quiet must not hold the dialogue, the port and a waiting action for good
bool MBusComponent::wired_quiet_wait_over_(uint32_t now) {
  if (now - this->wired_quiet_start_ < MBUS_WIRED_MAX_QUIET_WAIT_MS) {
    return false;
  }
  ESP_LOGW(TAG, "Wired link: failed, the line did not get quiet");
  return true;
}

MBusResult MBusComponent::wired_available_() const {
  if (this->wired_port_ == nullptr) {
    ESP_LOGW(TAG, "Datagrams can only be sent on an instance with uart_id or pn5180_id");
    return MBusResult::MBUS_RESULT_INVALID_REQUEST;
  }
  if (this->wired_state_ != MBusWiredState::MBUS_WIRED_STATE_IDLE || this->wired_port_->busy()) {
    return MBusResult::MBUS_RESULT_BUSY;
  }
  return MBusResult::MBUS_RESULT_OK;
}

MBusResult MBusComponent::start_wired_operation_(MBusWiredOperation operation, uint8_t attempts,
                                                 mbus_response_callback_t callback, void *context) {
  const MBusResult available = this->wired_available_();
  if (available != MBusResult::MBUS_RESULT_OK) {
    return available;
  }
  if (!this->wired_port_->begin(App.get_loop_component_start_time())) {
    return MBusResult::MBUS_RESULT_BUSY;
  }
  this->wired_operation_ = operation;
  this->wired_meter_bound_ = false;
  this->wired_max_attempts_ = attempts;
  this->wired_callback_ = callback;
  this->wired_callback_context_ = context;
  // A meter read by its secondary address is selected first: SND_NKE to 253 ends a selection, and another
  // instance may have selected a different meter since (EN 13757-7:2018, 8.4)
  MBusWiredState first_state = MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM;
  if (this->secondary_address_ != 0) {
    first_state = MBusWiredState::MBUS_WIRED_STATE_SEND_SELECTION;
    attempts = WIRED_MAX_ATTEMPTS;
  }
  this->wired_begin_datagram_(first_state, attempts);
  // The idle time counts from begin()
  this->wired_wait_idle_(first_state);
  this->enable_loop();
  return MBusResult::MBUS_RESULT_OK;
}

// Waits for the idle time between two datagrams, then goes on with next_state
void MBusComponent::wired_wait_idle_(MBusWiredState next_state) {
  this->wired_idle_next_state_ = next_state;
  this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_IDLE_TIME;
}

// Said once per direction: the meter keeps its "last FCB" bits over a restart of this device, and only SND_NKE
// clears them (EN 13757-2:2018, 5.7.7). The cyclic readout sends one first.
void MBusComponent::wired_warn_unknown_fcb_(bool snd) {
  if (snd ? this->wired_fcb_->snd_unknown : this->wired_fcb_->req_unknown) {
    if (snd) {
      this->wired_fcb_->snd_unknown = false;
    } else {
      this->wired_fcb_->req_unknown = false;
    }
    ESP_LOGW(TAG, "Wired link: no SND_NKE reached the meter yet, it may take this %s for a repetition",
             snd ? LOG_STR_LITERAL("SND_UD") : LOG_STR_LITERAL("REQ_UD2"));
  }
}

// The SND_NKE is accounted for where its answer ends, not here: the line may never get quiet after it
void MBusComponent::wired_after_nke_(bool acknowledged) {
  MBusWiredState next_state;
  if (this->secondary_address_ != 0) {
    next_state = this->wired_nke_count_ < MBUS_WIRED_NKE_COUNT_SELECTED
                     ? MBusWiredState::MBUS_WIRED_STATE_SEND_NKE
                     : MBusWiredState::MBUS_WIRED_STATE_SEND_SELECTION;
  } else if (acknowledged) {
    next_state = MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM;
  } else if (this->wired_nke_count_ < MBUS_WIRED_NKE_MAX_PRIMARY) {
    next_state = MBusWiredState::MBUS_WIRED_STATE_SEND_NKE;
  } else {
    // Reading without acknowledge is what EN 1434-3:2008, Annex D.2.1 e) asks for
    ESP_LOGD(TAG, "Wired link: no acknowledge of SND_NKE, reading anyway");
    next_state = MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM;
  }
  if (next_state != MBusWiredState::MBUS_WIRED_STATE_SEND_NKE) {
    this->wired_begin_datagram_(next_state, WIRED_MAX_ATTEMPTS);
  }
  if (acknowledged) {
    this->wired_wait_idle_(next_state);
  } else {
    this->wired_state_ = next_state;
  }
}

void MBusComponent::start_wired_readout_() {
  if (this->wired_state_ != MBusWiredState::MBUS_WIRED_STATE_IDLE) {
    ESP_LOGW(TAG, "Wired link: update skipped, the previous dialogue is still running");
    return;
  }
  this->wired_operation_ = MBusWiredOperation::MBUS_WIRED_OPERATION_READOUT;
  this->wired_max_attempts_ = WIRED_MAX_ATTEMPTS;
  this->wired_callback_ = nullptr;
  this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_START;
  this->enable_loop();
}

void MBusComponent::loop_wired_() {
  const uint32_t now = App.get_loop_component_start_time();

  switch (this->wired_state_) {
    case MBusWiredState::MBUS_WIRED_STATE_IDLE:
      return;
    case MBusWiredState::MBUS_WIRED_STATE_START:
      if (!this->wired_port_->begin(now)) {
        return;
      }
      this->wired_nke_count_ = 0;
      this->wired_datagram_count_ = 0;
      this->wired_meter_bound_ = false;
      // Another instance may just have received its answer on this line: the idle time counts from begin()
      this->wired_wait_idle_(MBusWiredState::MBUS_WIRED_STATE_SEND_NKE);
      return;
    case MBusWiredState::MBUS_WIRED_STATE_SEND_NKE:
      if (!this->wired_prepare_(now)) {
        return;
      }
      this->send_wired_short_(wired_datagram_codec::CONTROL_SND_NKE, 1, now);
      this->wired_nke_count_++;
      this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_NKE;
      return;
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_NKE: {
      bool acknowledged = false;
      switch (this->wired_port_->receive(now)) {
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING:
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE:
          break;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM:
          this->report_wired_link_datagram_();
          acknowledged = this->wired_port_->datagram().type == wired_datagram_codec::DatagramType::DATAGRAM_TYPE_ACK;
          if (acknowledged) {
            break;
          }
          [[fallthrough]];
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID:
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_INCOMPLETE:
          // Something else than an acknowledge came and may still be coming
          this->wired_note_nke_(false, true);
          this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_NKE_QUIET;
          this->wired_quiet_start_ = now;
          return;
      }
      this->wired_note_nke_(acknowledged, acknowledged);
      this->wired_after_nke_(acknowledged);
      return;
    }
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_NKE_QUIET: {
      // Not before the time for an acknowledge is over, and then when the line has been quiet for one answer time
      const bool quiet = this->wired_port_->quiet(now) == WiredQuietResult::WIRED_QUIET_RESULT_QUIET;
      if (quiet && this->wired_port_->answer_time_elapsed(now)) {
        this->wired_after_nke_(false);
      } else if (!quiet && this->wired_quiet_wait_over_(now)) {
        this->finish_wired_dialogue_(MBusResult::MBUS_RESULT_INVALID_RESPONSE);
      }
      return;
    }
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_IDLE_TIME:
      if (this->wired_port_->idle_time_elapsed(now)) {
        this->wired_state_ = this->wired_idle_next_state_;
      }
      return;
    case MBusWiredState::MBUS_WIRED_STATE_SEND_SELECTION: {
      if (!this->wired_prepare_(now)) {
        return;
      }
      const auto datagram = wired_datagram_codec::build_selection_datagram(this->secondary_address_);
      this->send_wired_(datagram.data(), datagram.size(), 1, now);
      this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_SELECTION_ACK;
      return;
    }
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_SELECTION_ACK: {
      const WiredReceiveResult received = this->wired_port_->receive(now);
      if (received == WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING) {
        return;
      }
      // A selection deselects every meter it does not name. Which one is selected now is known only after a clean
      // acknowledge with a quiet line behind it.
      this->wired_bus_->selected = nullptr;
      switch (received) {
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING:
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE:
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_INCOMPLETE:
          this->retry_wired_(LOG_STR("no acknowledge of the selection"), MBusResult::MBUS_RESULT_NO_RESPONSE);
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID:
          this->retry_wired_(LOG_STR("invalid answer to the selection"), MBusResult::MBUS_RESULT_INVALID_RESPONSE);
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM:
          break;
      }
      this->report_wired_link_datagram_();
      if (this->wired_port_->datagram().type != wired_datagram_codec::DatagramType::DATAGRAM_TYPE_ACK) {
        this->retry_wired_(LOG_STR("unexpected answer to the selection"), MBusResult::MBUS_RESULT_INVALID_RESPONSE);
        return;
      }
      this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_SELECTION_QUIET;
      return;
    }
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_SELECTION_QUIET:
      switch (this->wired_port_->quiet(now)) {
        case WiredQuietResult::WIRED_QUIET_RESULT_WAITING:
          return;
        case WiredQuietResult::WIRED_QUIET_RESULT_ACTIVITY:
          // More than one meter matched the selection if anything follows the acknowledge
          this->retry_wired_(LOG_STR("selection collision"), MBusResult::MBUS_RESULT_INVALID_RESPONSE, false);
          return;
        case WiredQuietResult::WIRED_QUIET_RESULT_QUIET:
          break;
      }
      this->wired_bus_->selected = this->wired_fcb_;
      this->wired_begin_datagram_(MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM, this->wired_max_attempts_);
      this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM;
      return;
    case MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM:
      if (!this->wired_prepare_(now)) {
        return;
      }
      switch (this->wired_operation_) {
        case MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_NKE:
          this->send_wired_short_(wired_datagram_codec::CONTROL_SND_NKE, 1, now);
          break;
        case MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_UD:
          // SND_UD is 53h or 73h (EN 13757-2:2018, 5.7.3.5)
          this->wired_sync_fcb_();
          // Said once per SND_UD, and for the meter the port has now
          if (this->wired_fcb_->snd_uncertain && this->wired_attempts_left_ == this->wired_max_attempts_) {
            ESP_LOGW(TAG, "Wired link: the last SND_UD got no valid answer, the meter may take this one for its "
                          "repetition unless SND_NKE is sent first");
          }
          this->wired_warn_unknown_fcb_(true);
          wired_datagram_codec::set_long_datagram_fcb(this->wired_tx_buffer_.data(), this->wired_tx_size_,
                                                      this->wired_fcb_->snd);
          this->send_wired_(this->wired_tx_buffer_.data(), this->wired_tx_size_,
                            wired_datagram_codec::LONG_DATAGRAM_MAX_SIZE, now);
          break;
        case MBusWiredOperation::MBUS_WIRED_OPERATION_REQUEST_UD2:
          this->wired_sync_fcb_();
          this->wired_warn_unknown_fcb_(false);
          [[fallthrough]];
        case MBusWiredOperation::MBUS_WIRED_OPERATION_READOUT:
          this->send_wired_short_(wired_datagram_codec::CONTROL_REQ_UD2, wired_datagram_codec::LONG_DATAGRAM_MAX_SIZE,
                                  now);
          break;
      }
      this->wired_state_ = MBusWiredState::MBUS_WIRED_STATE_WAIT_DATAGRAM;
      return;
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_DATAGRAM: {
      const WiredReceiveResult received = this->wired_port_->receive(now);
      if (received == WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING) {
        return;
      }
      const bool got_ack = received == WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM &&
                           this->wired_port_->datagram().type == wired_datagram_codec::DatagramType::DATAGRAM_TYPE_ACK;
      if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_NKE) {
        this->wired_note_nke_(got_ack, received != WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE);
      } else if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_UD &&
                 this->wired_port_->delivered()) {
        // Until a valid answer comes the meter may or may not have taken the command
        this->wired_fcb_->snd_uncertain = true;
      }
      switch (received) {
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING:
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_INCOMPLETE:
          this->retry_wired_(LOG_STR("incomplete response"), MBusResult::MBUS_RESULT_INVALID_RESPONSE);
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE:
          this->retry_wired_(LOG_STR("no response"), MBusResult::MBUS_RESULT_NO_RESPONSE);
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID:
          this->retry_wired_(LOG_STR("invalid response"), MBusResult::MBUS_RESULT_INVALID_RESPONSE);
          return;
        case WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM:
          break;
      }
      const wired_datagram_codec::Datagram &datagram = this->wired_port_->datagram();
      const bool ack = datagram.type == wired_datagram_codec::DatagramType::DATAGRAM_TYPE_ACK;
      // RSP_UD is 08h, 18h, 28h or 38h
      const bool rsp_ud = wired_datagram_codec::is_rsp_ud(datagram);
      bool valid = rsp_ud;
      if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_NKE) {
        valid = ack;
      } else if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_UD) {
        // A meter may answer a command with the data right away instead of an acknowledge
        valid = ack || rsp_ud;
      }
      if (!valid) {
        this->report_wired_link_datagram_();
        this->retry_wired_(LOG_STR("unexpected response"), MBusResult::MBUS_RESULT_INVALID_RESPONSE);
        return;
      }
      if (ack) {
        this->wired_next_fcb_();
        this->report_wired_link_datagram_();
        this->finish_wired_dialogue_(MBusResult::MBUS_RESULT_ACK);
        return;
      }
      MBusApplicationResult app_result;
      if (this->wired_address_ <= wired_datagram_codec::ADDRESS_PRIMARY_MAX &&
          datagram.address != this->wired_address_) {
        // Only the meter with this primary address answers a request to it (EN 13757-2:2018, 5.7.5), and it puts
        // that address into its answer
        ESP_LOGD(TAG, "Wired link: answer of address %u to a request to address %u", datagram.address,
                 this->wired_address_);
        app_result.other_meter = true;
      } else {
        this->handle_wired_link_datagram_(datagram, &app_result);
      }
      // Not an answer of the meter of this instance, so nothing it received: its FCB stays
      if (app_result.other_meter) {
        this->finish_wired_dialogue_(MBusResult::MBUS_RESULT_INVALID_RESPONSE);
        return;
      }
      this->wired_next_fcb_();
      this->report_wired_datagram_(app_result.result, app_result.ci, app_result.data);
      // The meter answered, so a repetition would change nothing: it refused, or its data cannot be read
      if (app_result.result != MBusResult::MBUS_RESULT_OK) {
        this->finish_wired_dialogue_(app_result.result, &app_result);
        return;
      }
      if (this->wired_operation_ == MBusWiredOperation::MBUS_WIRED_OPERATION_READOUT) {
        this->wired_datagram_count_++;
        // Reading goes on until an answer comes without DIF 1Fh (EN 13757-3:2018, 6.5)
        if (this->more_records_follow_) {
          if (this->wired_datagram_count_ < this->wired_max_datagrams_) {
            this->wired_begin_datagram_(MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM, WIRED_MAX_ATTEMPTS);
            this->wired_wait_idle_(MBusWiredState::MBUS_WIRED_STATE_SEND_DATAGRAM);
            return;
          }
          if (this->wired_max_datagrams_ > 1) {
            ESP_LOGW(TAG, "Wired link: the meter has more than max_datagrams=%u datagrams", this->wired_max_datagrams_);
          }
        }
      }
      this->finish_wired_dialogue_(MBusResult::MBUS_RESULT_OK, &app_result);
      return;
    }
    case MBusWiredState::MBUS_WIRED_STATE_WAIT_QUIET:
      if (this->wired_port_->quiet(now) != WiredQuietResult::WIRED_QUIET_RESULT_QUIET) {
        if (this->wired_quiet_wait_over_(now)) {
          this->finish_wired_dialogue_(this->wired_failure_result_);
        }
        return;
      }
      this->wired_attempts_left_--;
      if (this->wired_attempts_left_ > 0) {
        ESP_LOGD(TAG, "Wired link: retrying, attempts left=%u", this->wired_attempts_left_);
        this->wired_state_ = this->wired_retry_state_;
        return;
      }
      ESP_LOGW(TAG, "Wired link: failed, %s", LOG_STR_ARG(this->wired_failure_reason_));
      this->finish_wired_dialogue_(this->wired_failure_result_);
      return;
  }
}

// The datagram and its repetitions
static uint8_t attempts_for(uint8_t max_retries) { return max_retries == UINT8_MAX ? UINT8_MAX : max_retries + 1; }

MBusResult MBusComponent::send_nke(uint8_t max_retries, mbus_response_callback_t callback, void *context) {
  return this->start_wired_operation_(MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_NKE, attempts_for(max_retries),
                                      callback, context);
}

MBusResult MBusComponent::request_ud2(uint8_t max_retries, mbus_response_callback_t callback, void *context,
                                      bool parse_records) {
  const MBusResult result = this->start_wired_operation_(MBusWiredOperation::MBUS_WIRED_OPERATION_REQUEST_UD2,
                                                         attempts_for(max_retries), callback, context);
  if (result == MBusResult::MBUS_RESULT_OK) {
    this->wired_parse_records_ = parse_records;
  }
  return result;
}

MBusResult MBusComponent::send_ud(uint8_t ci, const uint8_t *data, size_t length, uint8_t max_retries,
                                  mbus_response_callback_t callback, void *context) {
  // The buffer of a running SND_UD must stay as it is
  const MBusResult available = this->wired_available_();
  if (available != MBusResult::MBUS_RESULT_OK) {
    return available;
  }
  if (this->secondary_address_ != 0 && ci == ci_codec::CI_SELECT) {
    // The selection datagram is not part of the FCB sequence, and which meter is selected is kept track of here
    ESP_LOGW(TAG, "SND_UD with a selection is refused: an instance with secondary_address selects its meter itself");
    return MBusResult::MBUS_RESULT_INVALID_REQUEST;
  }
  // The FCB is set when the datagram is sent
  this->wired_tx_size_ =
      wired_datagram_codec::build_long_datagram(wired_datagram_codec::CONTROL_SND_UD, this->wired_address_, ci, data,
                                                length, this->wired_tx_buffer_.data(), this->wired_tx_buffer_.size());
  if (this->wired_tx_size_ == 0 || this->wired_tx_size_ > this->wired_port_->max_datagram_size()) {
    ESP_LOGW(TAG, "SND_UD with %u data bytes does not fit a datagram", static_cast<unsigned>(length));
    return MBusResult::MBUS_RESULT_INVALID_REQUEST;
  }
  return this->start_wired_operation_(MBusWiredOperation::MBUS_WIRED_OPERATION_SEND_UD, attempts_for(max_retries),
                                      callback, context);
}
#else
static MBusResult no_wired_instance() {
  ESP_LOGW(TAG, "Datagrams can only be sent on an instance with uart_id or pn5180_id");
  return MBusResult::MBUS_RESULT_INVALID_REQUEST;
}

MBusResult MBusComponent::send_nke(uint8_t max_retries, mbus_response_callback_t callback, void *context) {
  return no_wired_instance();
}

MBusResult MBusComponent::request_ud2(uint8_t max_retries, mbus_response_callback_t callback, void *context,
                                      bool parse_records) {
  return no_wired_instance();
}

MBusResult MBusComponent::send_ud(uint8_t ci, const uint8_t *data, size_t length, uint8_t max_retries,
                                  mbus_response_callback_t callback, void *context) {
  return no_wired_instance();
}
#endif

}  // namespace esphome::mbus
