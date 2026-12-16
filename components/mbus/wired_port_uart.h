#pragma once

#include <cstddef>
#include <cstdint>

// Times of wired M-Bus on a UART, which follow from the baud rate, and the wake-up of the optical interface.
// This part is free of ESPHome dependencies.
namespace esphome::mbus::wired_uart_times {

// Bits on the line per byte: start bit, 8 data bits, even parity, stop bit (EN 13757-2:2018, 5.4)
static constexpr uint32_t BITS_PER_BYTE = 11;
// Longest answer time of a meter, counted from the end of the datagram sent to it, in bit times plus a fixed part
// (EN 13757-2:2018, 5.7.6)
static constexpr uint32_t ANSWER_TIME_BITS = 330;
static constexpr uint32_t ANSWER_TIME_EXTRA_MS = 50;

// Time on the line in ms, rounded up
inline uint32_t bits_to_ms(uint32_t bits, uint32_t baud_rate) {
  return static_cast<uint32_t>((static_cast<uint64_t>(bits) * 1000 + baud_rate - 1) / baud_rate);
}

// Time from handing a datagram of tx_size bytes to the UART until an answer of up to rx_size bytes has arrived
inline uint32_t answer_timeout_ms(size_t tx_size, size_t rx_size, uint32_t baud_rate) {
  const uint32_t bits = static_cast<uint32_t>(tx_size + rx_size) * BITS_PER_BYTE + ANSWER_TIME_BITS;
  return bits_to_ms(bits, baud_rate) + ANSWER_TIME_EXTRA_MS;
}

// Wake-up of a meter on the optical interface (EN 1434-3:2008, 5.1.1): alternating zeros and ones for
// (2.2 +- 0.1) s after an idle time of more than 330 bit times, then a pause of 33 to 330 bit times. 55h in 8N1
// gives the alternating pattern: start bit 0, data bits 1 0 1 0 1 0 1 0 (LSB first), stop bit 1. With a parity
// bit the pattern would break.
// The pause is deliberately longer than the 330 bit times of the standard (137 ms at 2400 Bd): meters may need
// more to get ready (the software of one manufacturer waits about 0.9 s), and none is expected to fall asleep
// again within a second.
static constexpr uint8_t WAKEUP_BYTE = 0x55;
static constexpr uint32_t WAKEUP_BITS_PER_BYTE = 10;
static constexpr uint32_t WAKEUP_DURATION_MS = 2200;
static constexpr uint32_t WAKEUP_PAUSE_MS = 400;

inline uint32_t wakeup_byte_count(uint32_t baud_rate) {
  return static_cast<uint32_t>(static_cast<uint64_t>(baud_rate) * WAKEUP_DURATION_MS / (WAKEUP_BITS_PER_BYTE * 1000));
}

}  // namespace esphome::mbus::wired_uart_times

#ifdef USE_MBUS_WIRED_UART
#include "esphome/components/uart/uart.h"

#include "wired_datagram_codec.h"
#include "wired_port.h"

#include <span>

namespace esphome::mbus {

// Port of the wired link layer to a UART: a level converter for the two-wire bus or an optical head. Holds the
// times that follow from the baud rate, the wake-up of the optical interface and the buffer of the answer. Several
// ports may share one UART (several meters on one bus); only one of them has the UART at a time.
class UartPort final : public WiredPort, public uart::UARTDevice {
 public:
  explicit UartPort(uart::UARTComponent *uart);
  void set_wakeup_after_idle(uint32_t wakeup_after_idle) {
    this->wakeup_after_idle_ = wakeup_after_idle;
    this->wakeup_enabled_ = true;
  }

  bool busy() const override;
  bool begin(uint32_t now) override;
  WiredPrepareResult prepare(uint32_t now) override;
  void send(std::span<const uint8_t> datagram, size_t max_response_size, uint32_t now) override;
  WiredReceiveResult receive(uint32_t now) override;
  const wired_datagram_codec::Datagram &datagram() const override { return this->receiver_.datagram(); }
  std::span<const uint8_t> raw() const override { return {this->receiver_.data(), this->receiver_.size()}; }
  bool answer_time_elapsed(uint32_t now) override;
  bool idle_time_elapsed(uint32_t now) override;
  WiredQuietResult quiet(uint32_t now) override;
  void invalidate() override { this->wakeup_forced_ = true; }
  void release() override { this->active_ = false; }
  size_t max_datagram_size() const override { return wired_datagram_codec::LONG_DATAGRAM_MAX_SIZE; }
  void dump_config() override;

 protected:
  enum class WakeupState : uint8_t {
    WAKEUP_STATE_NONE,
    WAKEUP_STATE_SEND,
    WAKEUP_STATE_DRAIN,
    WAKEUP_STATE_PAUSE,
  };

  void set_parity_(uart::UARTParityOptions parity);

  // Ports with a UART, chained to find out whether the UART of this one is in use
  UartPort *next_{nullptr};
  wired_datagram_codec::DatagramReceiver receiver_;
  WiredReceiveResult result_{WiredReceiveResult::WIRED_RECEIVE_RESULT_NO_RESPONSE};
  // Between begin() and release()
  bool active_{false};
  WakeupState wakeup_state_{WakeupState::WAKEUP_STATE_NONE};
  bool wakeup_enabled_{false};
  // Set at boot and by invalidate(): the meter is taken to be asleep whatever the idle time says
  bool wakeup_forced_{true};
  // Wake-up of the optical interface: sent before a datagram if the line was idle for longer than this
  uint32_t wakeup_after_idle_{0};
  // Start of the wake-up on the line, what was sent and what is left to send of it, and the last write
  uint32_t wakeup_start_{0};
  uint32_t wakeup_sent_{0};
  uint32_t wakeup_remaining_{0};
  uint32_t wakeup_timer_{0};
  // End of the last byte sent or received
  uint32_t last_activity_{0};
  // When the datagram was written and how long its answer may take from then
  uint32_t answer_start_{0};
  uint32_t answer_timeout_{0};
  // Where the idle time between two datagrams and the wait for a quiet line count from
  uint32_t idle_start_{0};
  uint32_t quiet_start_{0};
};

}  // namespace esphome::mbus
#endif
