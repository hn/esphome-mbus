#include "pn5180_spi.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::pn5180_spi {

ESPHOME_LOG_TAG(TAG, "pn5180_spi");

void PN5180Spi::setup() {
  this->spi_setup();
  this->busy_pin_->setup();
  pn5180::PN5180::setup();
}

void PN5180Spi::dump_config() {
  pn5180::PN5180::dump_config();
  LOG_PIN("  CS Pin: ", this->cs_);
  LOG_PIN("  BUSY Pin: ", this->busy_pin_);
}

bool PN5180Spi::wait_busy_(bool level) {
  const uint32_t start = micros();
  while (this->busy_pin_->digital_read() != level) {
    if (micros() - start > BUSY_TIMEOUT_US) {
      return false;
    }
  }
  return true;
}

// One SPI frame: wait until the chip is free, send, then hold CS until BUSY rises and wait until it falls again
bool PN5180Spi::write_frame(std::span<const uint8_t> head, std::span<const uint8_t> data) {
  if (!this->wait_busy_(false)) {
    return false;
  }
  this->enable();
  this->write_array(head.data(), head.size());
  if (!data.empty()) {
    this->write_array(data.data(), data.size());
  }
  const bool taken = this->wait_busy_(true);
  this->disable();
  return taken && this->wait_busy_(false);
}

bool PN5180Spi::read_frame(std::span<uint8_t> data) {
  if (!this->wait_busy_(false)) {
    return false;
  }
  this->enable();
  this->read_array(data.data(), data.size());
  const bool taken = this->wait_busy_(true);
  this->disable();
  return taken && this->wait_busy_(false);
}

}  // namespace esphome::pn5180_spi
