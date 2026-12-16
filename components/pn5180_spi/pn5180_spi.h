#pragma once

#include "esphome/components/pn5180/pn5180.h"
#include "esphome/components/spi/spi.h"
#include "esphome/core/gpio_pin.h"

#include <span>

namespace esphome::pn5180_spi {

// The host interface of the PN5180: SPI with the BUSY line as handshake
class PN5180Spi final : public pn5180::PN5180,
                        public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW,
                                              spi::CLOCK_PHASE_LEADING, spi::DATA_RATE_1MHZ> {
 public:
  void set_busy_pin(GPIOPin *busy_pin) { this->busy_pin_ = busy_pin; }

  void setup() override;
  void dump_config() override;

 protected:
  bool wait_busy_(bool level);
  bool write_frame(std::span<const uint8_t> head, std::span<const uint8_t> data) override;
  bool read_frame(std::span<uint8_t> data) override;

  // The longest wait for BUSY within one SPI frame, during which nothing else runs. The datasheet names no time.
  // Measured (firmware 4.0): 1.6 ms behind RF_ON, 0.7 ms behind LOAD_RF_CONFIG, below 20 us behind everything else.
  static constexpr uint32_t BUSY_TIMEOUT_US = 5000;

  GPIOPin *busy_pin_{nullptr};
};

}  // namespace esphome::pn5180_spi
