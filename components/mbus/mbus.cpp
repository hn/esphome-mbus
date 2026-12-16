#include "mbus.h"
#include "wireless_frame_codec.h"

#include "esphome/core/log.h"

#include <cinttypes>

namespace esphome::mbus {

ESPHOME_LOG_TAG(TAG, "mbus");

void MBusComponent::setup() {
  // First, so a component that failed here is not left registered with a radio
  if (this->security_ != nullptr) {
    this->init_decryptor_();
    if (this->is_failed()) {
      return;
    }
  }
#ifdef USE_MBUS_CC1101
  if (this->radio_cc1101_ != nullptr) {
    this->radio_cc1101_->register_listener(this);
  }
#endif
#ifdef USE_MBUS_SX126X
  if (this->radio_sx126x_ != nullptr) {
    this->radio_sx126x_->register_listener(this);
  }
#endif
#ifdef USE_MBUS_SX127X
  if (this->radio_sx127x_ != nullptr) {
    this->radio_sx127x_->register_listener(this);
  }
#endif
}

void MBusComponent::dump_config() {
  const LogString *radio = nullptr;
#ifdef USE_MBUS_CC1101
  if (this->radio_cc1101_ != nullptr) {
    radio = LOG_STR("CC1101");
  }
#endif
#ifdef USE_MBUS_SX126X
  if (this->radio_sx126x_ != nullptr) {
    radio = LOG_STR("SX126x");
  }
#endif
#ifdef USE_MBUS_SX127X
  if (this->radio_sx127x_ != nullptr) {
    radio = LOG_STR("SX127x");
  }
#endif
  if (radio != nullptr) {
    ESP_LOGCONFIG(TAG,
                  "M-Bus:\n"
                  "  Source: %s Radio",
                  LOG_STR_ARG(radio));
  } else {
    ESP_LOGCONFIG(TAG, "M-Bus:");
  }
#ifdef USE_MBUS_WIRED
  if (this->wired_port_ != nullptr) {
    this->wired_port_->dump_config();
    LOG_UPDATE_INTERVAL(this);
    if (this->secondary_address_ == 0) {
      ESP_LOGCONFIG(TAG,
                    "  Max datagrams: %u\n"
                    "  Primary address: %u",
                    this->wired_max_datagrams_, this->wired_address_);
    } else {
      ESP_LOGCONFIG(TAG,
                    "  Max datagrams: %u\n"
                    "  Secondary address: 0x%016" PRIX64,
                    this->wired_max_datagrams_, this->secondary_address_);
    }
  }
#endif
  if (this->meter_id_ != 0) {
    ESP_LOGCONFIG(TAG, "  Meter ID: 0x%08X", static_cast<unsigned>(this->meter_id_));
  }
  ESP_LOGCONFIG(TAG,
                "  Decryption key: %s\n"
                "  Compact frames: %s\n"
                "  Dump records: %s",
                YESNO(this->security_ != nullptr), YESNO(this->reads_compact_frames_()),
                YESNO(this->dump_records_enabled_));
#ifdef USE_MBUS_RECORD_PUBLISHER
  if (this->dump_publisher_ != nullptr) {
    this->dump_publisher_(TAG);
  }
#endif
}

#ifdef USE_MBUS_CC1101
void MBusComponent::on_packet(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) {
  // CC1101 callback: keep it short, defer parsing to loop().
  MBusReceiveMeta meta;
  meta.rssi = rssi;
  meta.freq_offset = freq_offset;
  meta.lqi = lqi;
  this->enqueue_packet_(packet, meta);
}
#endif

#if defined(USE_MBUS_SX126X) || defined(USE_MBUS_SX127X)
void MBusComponent::on_packet(std::span<const uint8_t> packet, float rssi, float /*snr*/) {
  // SX126x/SX127x callback: no frequency offset or LQI available.
  MBusReceiveMeta meta;
  meta.rssi = rssi;
  this->enqueue_packet_(packet, meta);
}
#endif

#ifdef USE_MBUS_RADIO
void MBusComponent::enqueue_packet_(std::span<const uint8_t> packet, const MBusReceiveMeta &meta) {
  if (packet.empty()) {
    return;
  }
  if (packet.size() > MBUS_MAX_RADIO_PACKET_SIZE) {
    ESP_LOGD(TAG, "Ignoring packet longer than any frame: bytes=%u", static_cast<unsigned>(packet.size()));
    return;
  }
  while (this->radio_->pending_packets.free_space() < sizeof(PendingRadioPacket) + packet.size()) {
    ESP_LOGW(TAG, "Packet queue full, dropping oldest packet");
    this->dequeue_packet_();
  }
  const PendingRadioPacket pending{static_cast<uint16_t>(packet.size()), meta};
  this->radio_->pending_packets.push(reinterpret_cast<const uint8_t *>(&pending), sizeof(pending));
  this->radio_->pending_packets.push(packet.data(), packet.size());
  this->enable_loop();
}

PendingRadioPacket MBusComponent::dequeue_packet_() {
  PendingRadioPacket pending;
  this->radio_->pending_packets.pop(reinterpret_cast<uint8_t *>(&pending), sizeof(pending));
  this->radio_->pending_packets.pop(this->radio_packet_, pending.length);
  return pending;
}
#endif

void MBusComponent::update() {
#ifdef USE_MBUS_WIRED
  if (this->wired_port_ != nullptr) {
    this->start_wired_readout_();
  }
#endif
}

void MBusComponent::loop() {
#ifdef USE_MBUS_WIRED
  if (this->wired_port_ != nullptr) {
    this->loop_wired_();
    // A handler may have started the next dialogue
    if (this->wired_state_ != MBusWiredState::MBUS_WIRED_STATE_IDLE) {
      return;
    }
  }
#endif
#ifdef USE_MBUS_RADIO
  if (this->radio_ != nullptr && !this->radio_->pending_packets.empty()) {
    const PendingRadioPacket pending = this->dequeue_packet_();
    const std::span<uint8_t> packet(this->radio_packet_, pending.length);
    if (packet[0] == wireless_frame_codec::MODE_C_PREFIX) {
      this->parse_c_mode_(packet, pending.meta);
    } else {
      this->parse_t_mode_(packet, pending.meta);
    }
    if (!this->radio_->pending_packets.empty()) {
      return;
    }
  }
#endif
  // Nothing to do until the next packet, update() or action, which all enable the loop again
  this->disable_loop();
}

}  // namespace esphome::mbus
