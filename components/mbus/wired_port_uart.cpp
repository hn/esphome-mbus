#include "esphome/core/defines.h"

#ifdef USE_MBUS_WIRED_UART
#include "wired_port_uart.h"

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#include <algorithm>

// Port of the wired link layer to a UART: times, wake-up of the optical interface and RX assembly
namespace esphome::mbus {

ESPHOME_LOG_TAG(TAG, "mbus");

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
static UartPort *uart_ports = nullptr;

UartPort::UartPort(uart::UARTComponent *uart) {
  this->set_uart_parent(uart);
  this->next_ = uart_ports;
  uart_ports = this;
}

void UartPort::dump_config() {
  if (this->wakeup_enabled_) {
    ESP_LOGCONFIG(TAG,
                  "  Source: Wired UART\n"
                  "  Wake-up after idle: %ums",
                  static_cast<unsigned>(this->wakeup_after_idle_));
  } else {
    ESP_LOGCONFIG(TAG, "  Source: Wired UART");
  }
}

// Several ports may share one UART (several meters on one bus); only one of them may talk at a time.
bool UartPort::busy() const {
  for (const UartPort *other = uart_ports; other != nullptr; other = other->next_) {
    if (other != this && other->parent_ == this->parent_ && other->active_) {
      return true;
    }
  }
  return false;
}

bool UartPort::begin(uint32_t now) {
  if (this->busy()) {
    return false;
  }
  this->active_ = true;
  // Keeps the idle time if this follows an answer directly
  this->idle_start_ = now;
  return true;
}

void UartPort::send(std::span<const uint8_t> datagram, size_t max_response_size, uint32_t now) {
  const uint32_t baud_rate = this->parent_->get_baud_rate();
  // Whatever is left of an earlier dialogue must not be taken for the answer
  this->discard_available();
  this->receiver_.reset();
  this->result_ = WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
  this->write_array(datagram.data(), datagram.size());
  // The answer time counts from the end of the datagram (EN 13757-2:2018, 5.7.6), which leaves the UART
  // size * 11 bit times after this call. loop() sees the last byte up to one loop interval late.
  this->answer_start_ = now;
  this->answer_timeout_ =
      wired_uart_times::answer_timeout_ms(datagram.size(), max_response_size, baud_rate) + App.get_loop_interval();
  this->last_activity_ =
      now + wired_uart_times::bits_to_ms(datagram.size() * wired_uart_times::BITS_PER_BYTE, baud_rate);
}

WiredReceiveResult UartPort::receive(uint32_t now) {
  if (this->result_ != WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING) {
    return this->result_;
  }
  // The UART buffer may be smaller than a long datagram, so take what is there on every pass
  size_t available;
  while ((available = this->available()) > 0) {
    const size_t count = std::min(available, this->receiver_.wanted());
    if (count == 0 || !this->read_array(this->receiver_.tail(), count)) {
      break;
    }
    this->receiver_.advance(count);
    this->last_activity_ = now;
  }
  switch (this->receiver_.result()) {
    case wired_datagram_codec::ReceiveResult::RECEIVE_RESULT_WAITING:
      if (now - this->answer_start_ < this->answer_timeout_) {
        return WiredReceiveResult::WIRED_RECEIVE_RESULT_WAITING;
      }
      this->result_ = this->receiver_.size() > 0 ? WiredReceiveResult::WIRED_RECEIVE_RESULT_INCOMPLETE
                                                 : WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE;
      break;
    case wired_datagram_codec::ReceiveResult::RECEIVE_RESULT_INVALID:
      this->result_ = WiredReceiveResult::WIRED_RECEIVE_RESULT_INVALID;
      break;
    case wired_datagram_codec::ReceiveResult::RECEIVE_RESULT_DATAGRAM:
      this->result_ = WiredReceiveResult::WIRED_RECEIVE_RESULT_DATAGRAM;
      break;
  }
  this->idle_start_ = now;
  this->quiet_start_ = now;
  return this->result_;
}

bool UartPort::answer_time_elapsed(uint32_t now) { return now - this->answer_start_ >= this->answer_timeout_; }

// The line has to be idle for 11 bit times between two datagrams (EN 13757-2:2018, 5.5.3)
bool UartPort::idle_time_elapsed(uint32_t now) {
  return now - this->idle_start_ >=
         wired_uart_times::bits_to_ms(wired_uart_times::BITS_PER_BYTE, this->parent_->get_baud_rate());
}

// A meter may still be sending: the line is quiet when nothing arrived for one answer time
WiredQuietResult UartPort::quiet(uint32_t now) {
  if (this->available() > 0) {
    this->discard_available();
    this->quiet_start_ = now;
    return WiredQuietResult::WIRED_QUIET_RESULT_ACTIVITY;
  }
  const uint32_t answer_time =
      wired_uart_times::answer_timeout_ms(0, 0, this->parent_->get_baud_rate()) + App.get_loop_interval();
  if (now - this->quiet_start_ < answer_time) {
    return WiredQuietResult::WIRED_QUIET_RESULT_WAITING;
  }
  return WiredQuietResult::WIRED_QUIET_RESULT_QUIET;
}

void UartPort::set_parity_(uart::UARTParityOptions parity) {
  this->parent_->set_parity(parity);
#if defined(USE_ESP32) || defined(USE_ESP8266)
  this->parent_->load_settings(false);
#endif
}

// Sends the wake-up if one is due and is ready when it is over
WiredPrepareResult UartPort::prepare(uint32_t now) {
  switch (this->wakeup_state_) {
    case WakeupState::WAKEUP_STATE_NONE: {
      if (!this->wakeup_enabled_) {
        return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
      }
      // The last activity may lie a few ms ahead: it is the end of a datagram on the line
      const int32_t idle = static_cast<int32_t>(now - this->last_activity_);
      if (!this->wakeup_forced_ && idle < static_cast<int32_t>(this->wakeup_after_idle_)) {
        return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
      }
      ESP_LOGD(TAG, "Wired UART: sending wake-up");
      this->wakeup_forced_ = false;
      this->discard_available();
      this->set_parity_(uart::UART_CONFIG_PARITY_NONE);
      this->wakeup_remaining_ = wired_uart_times::wakeup_byte_count(this->parent_->get_baud_rate());
      this->wakeup_sent_ = 0;
      this->wakeup_start_ = now;
      this->wakeup_timer_ = now;
      this->wakeup_state_ = WakeupState::WAKEUP_STATE_SEND;
      return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
    }
    case WakeupState::WAKEUP_STATE_SEND: {
      uint8_t pattern[32];
      std::fill_n(pattern, sizeof(pattern), wired_uart_times::WAKEUP_BYTE);
      const uint32_t baud_rate = this->parent_->get_baud_rate();
      // End of what has been written so far, if the transmitter never ran dry
      uint32_t line_end =
          this->wakeup_start_ +
          wired_uart_times::bits_to_ms(this->wakeup_sent_ * wired_uart_times::WAKEUP_BITS_PER_BYTE, baud_rate);
      if (static_cast<int32_t>(now - line_end) > 0) {
        // It did run dry: the bytes written now start late
        this->wakeup_start_ += now - line_end;
      }
      // Keep the transmitter fed without blocking: take the room there is, pass by pass
      size_t room = this->parent_->paced_write_room(this->wakeup_timer_);
      this->wakeup_timer_ = now;
      while (room > 0 && this->wakeup_remaining_ > 0) {
        const size_t count = std::min({room, static_cast<size_t>(this->wakeup_remaining_), sizeof(pattern)});
        this->write_array(pattern, count);
        room -= count;
        this->wakeup_remaining_ -= count;
        this->wakeup_sent_ += count;
      }
      if (this->wakeup_remaining_ == 0) {
        this->wakeup_state_ = WakeupState::WAKEUP_STATE_DRAIN;
      }
      return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
    }
    case WakeupState::WAKEUP_STATE_DRAIN: {
      // The byte format may only change once the last byte has left the transmitter; that moment is taken from
      // the line time, because flush() would block
      const uint32_t line_end = this->wakeup_start_ + wired_uart_times::bits_to_ms(
                                                          this->wakeup_sent_ * wired_uart_times::WAKEUP_BITS_PER_BYTE,
                                                          this->parent_->get_baud_rate());
      if (static_cast<int32_t>(now - line_end) < 0) {
        return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
      }
      this->set_parity_(uart::UART_CONFIG_PARITY_EVEN);
      this->discard_available();
      this->wakeup_timer_ = line_end;
      this->wakeup_state_ = WakeupState::WAKEUP_STATE_PAUSE;
      return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
    }
    case WakeupState::WAKEUP_STATE_PAUSE:
      if (now - this->wakeup_timer_ < wired_uart_times::WAKEUP_PAUSE_MS) {
        return WiredPrepareResult::WIRED_PREPARE_RESULT_WAITING;
      }
      this->last_activity_ = now;
      this->wakeup_state_ = WakeupState::WAKEUP_STATE_NONE;
      return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
  }
  return WiredPrepareResult::WIRED_PREPARE_RESULT_READY;
}

}  // namespace esphome::mbus
#endif
