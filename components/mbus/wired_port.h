#pragma once

#include "wired_datagram_codec.h"

#include <cstddef>
#include <cstdint>
#include <span>

// The way to a wired meter below the wired link layer: the transmission of EN 60870-5-1 with its times, where
// wired_link.cpp is the procedure of EN 60870-5-2 (EN 13757-2:2018, 5.7.1). The wired link layer talks to its meter
// only through this interface and knows neither a baud rate nor a UART.
namespace esphome::mbus {

enum class WiredPrepareResult : uint8_t {
  WIRED_PREPARE_RESULT_WAITING,
  WIRED_PREPARE_RESULT_READY,
  WIRED_PREPARE_RESULT_FAILED,
};

enum class WiredReceiveResult : uint8_t {
  WIRED_RECEIVE_RESULT_WAITING,
  // A valid datagram of a meter is in datagram()
  WIRED_RECEIVE_RESULT_DATAGRAM,
  // Something arrived that is no valid datagram
  WIRED_RECEIVE_RESULT_INVALID,
  // The time for an answer is over and nothing arrived
  WIRED_RECEIVE_RESULT_NO_RESPONSE,
  // The time for an answer is over and a datagram is not complete
  WIRED_RECEIVE_RESULT_INCOMPLETE,
};

enum class WiredQuietResult : uint8_t {
  WIRED_QUIET_RESULT_WAITING,
  WIRED_QUIET_RESULT_QUIET,
  // Something arrived since the last call; the time to wait starts again
  WIRED_QUIET_RESULT_ACTIVITY,
};

// Order of the calls for one dialogue: begin() once, then for every datagram prepare() until it is ready, send(),
// receive() until it has a result, and release() at the end. The port owns the buffer of the answer and hands out
// references only. All times are the ones of a loop pass (App.get_loop_component_start_time()).
class WiredPort {
 public:
  // The medium is in use by another instance
  virtual bool busy() const = 0;
  // Start of a dialogue: takes the medium. False if it is in use. Counterpart of release().
  virtual bool begin(uint32_t now) = 0;
  // In front of every datagram (UART: wake-up of the optical interface). Ready at once if there is nothing to do.
  virtual WiredPrepareResult prepare(uint32_t now) = 0;
  // Sends a datagram; max_response_size is the longest answer expected, which the UART takes its answer time from
  virtual void send(std::span<const uint8_t> datagram, size_t max_response_size, uint32_t now) = 0;
  // Collects the answer. A result other than waiting stays until the next send().
  virtual WiredReceiveResult receive(uint32_t now) = 0;
  // The datagram received, taken apart into its fields; valid after receive() said datagram
  virtual const wired_datagram_codec::Datagram &datagram() const = 0;
  // The bytes of the answer as they arrived, also of an invalid or incomplete one; valid until the next send()
  virtual std::span<const uint8_t> raw() const = 0;
  // The time the answer to the last send() may take is over, whatever receive() said in the meantime
  virtual bool answer_time_elapsed(uint32_t now) = 0;
  // The idle time between two datagrams is over (EN 13757-2:2018, 5.5.3: 11 bit times on a UART). Counts from
  // begin() and from the end of receive().
  virtual bool idle_time_elapsed(uint32_t now) = 0;
  // Waits for one answer time without anything arriving, counted from the end of receive(). What activity means
  // is up to the wired link layer.
  virtual WiredQuietResult quiet(uint32_t now) = 0;
  // False if the datagram of the last send() provably did not reach a meter; valid once receive() has a result.
  // A port that cannot tell says true.
  virtual bool delivered() const { return true; }
  // Changes when the port finds another meter than the one before, as far as it can tell (NFC: another tag);
  // valid once prepare() is ready
  virtual uint8_t meter_generation() const { return 0; }
  // The next prepare() has to run in full (UART: forces the wake-up)
  virtual void invalidate() = 0;
  // End of the dialogue, successful or not. The answer stays valid.
  virtual void release() = 0;
  // Largest datagram the port can send
  virtual size_t max_datagram_size() const = 0;
  virtual void dump_config() = 0;
};

}  // namespace esphome::mbus
