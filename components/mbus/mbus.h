#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/string_ref.h"

#ifdef USE_MBUS_CC1101
#include "esphome/components/cc1101/cc1101.h"
#endif
#ifdef USE_MBUS_SX126X
#include "esphome/components/sx126x/sx126x.h"
#endif
#ifdef USE_MBUS_SX127X
#include "esphome/components/sx127x/sx127x.h"
#endif

#include "afl_codec.h"
#ifdef USE_MBUS_COMPACT_FRAMES
#include "compact_frame_codec.h"
#endif
#include "crypto.h"
#include "wired_datagram_codec.h"
#include "wired_port.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace esphome::mbus {

// Hex dumps in log lines are cut off after this many bytes
static constexpr size_t MBUS_MAX_LOG_BYTES = 64;

enum class MBusWirelessFrameFormat : uint8_t {
  MBUS_WIRELESS_FRAME_FORMAT_UNKNOWN,
  MBUS_WIRELESS_FRAME_FORMAT_A,
  MBUS_WIRELESS_FRAME_FORMAT_B
};

#ifdef USE_MBUS_WIRED
enum class MBusWiredOperation : uint8_t {
  // SND_NKE, selection if needed, REQ_UD2 until the meter has no more datagrams
  MBUS_WIRED_OPERATION_READOUT,
  MBUS_WIRED_OPERATION_SEND_NKE,
  MBUS_WIRED_OPERATION_REQUEST_UD2,
  MBUS_WIRED_OPERATION_SEND_UD,
};

enum class MBusWiredState : uint8_t {
  MBUS_WIRED_STATE_IDLE,
  MBUS_WIRED_STATE_START,
  MBUS_WIRED_STATE_SEND_NKE,
  MBUS_WIRED_STATE_WAIT_NKE,
  MBUS_WIRED_STATE_WAIT_NKE_QUIET,
  MBUS_WIRED_STATE_WAIT_IDLE_TIME,
  MBUS_WIRED_STATE_SEND_SELECTION,
  MBUS_WIRED_STATE_WAIT_SELECTION_ACK,
  MBUS_WIRED_STATE_WAIT_SELECTION_QUIET,
  MBUS_WIRED_STATE_SEND_DATAGRAM,
  MBUS_WIRED_STATE_WAIT_DATAGRAM,
  MBUS_WIRED_STATE_WAIT_QUIET,
};
#endif

// What the component made of a received datagram, or how a datagram sent with send_nke(), request_ud2() or
// send_ud() ended
enum class MBusResult : uint8_t {
  MBUS_RESULT_OK,
  // The meter answered with the single character acknowledge
  MBUS_RESULT_ACK,
  // Another dialogue is running on this instance or on its UART or reader, or the reader cannot start one
  MBUS_RESULT_BUSY,
  MBUS_RESULT_NO_RESPONSE,
  MBUS_RESULT_INVALID_RESPONSE,
  // The datagram cannot be sent: too much data, a selection on an instance that selects by itself, or the instance
  // has neither uart_id nor pn5180_id
  MBUS_RESULT_INVALID_REQUEST,
  // The meter answered with an application error (CI 6Eh, 6Fh or 70h) instead of data
  MBUS_RESULT_APPLICATION_ERROR,
  // The datagram is valid and its data is readable, but was not read or not read to its end: a CI field that is
  // not implemented, records that end early, a compact frame whose format is not known
  MBUS_RESULT_NOT_DECODED,
  // The data could not be decrypted or not be verified (EN 13757-3:2018, Table 21, code 20h): no key, wrong key,
  // a security mode that is not implemented, a wrong MAC, unprotected data although a key is configured
  MBUS_RESULT_SECURITY_ERROR,
  // The port could not get ready for a datagram
  MBUS_RESULT_NOT_READY,
};

const LogString *mbus_result_to_str(MBusResult result);
// The three letters of a manufacturer code (EN 13757-7:2018, 7.5.2); out takes 4 bytes
void manufacturer_to_str(uint16_t manufacturer, char *out);

// What comes with a result. x and data are only valid while the callback runs.
struct MBusResponse {
  // CI field that data belongs to; 0 without a datagram
  uint8_t ci{0};
  // The datagram as received: on the wire from its first to its last byte, on the radio from the L field on
  // without CRCs. Empty if no valid datagram was received.
  std::span<const uint8_t> x{};
  // Everything behind the last header that could be read. The result tells what it is: plain application data
  // (ok, not decoded), the error bytes of the meter (application error), data as received that could not be
  // decrypted or verified (security error).
  std::span<const uint8_t> data{};
};

using mbus_response_callback_t = void (*)(void *context, MBusResult result, const MBusResponse &response);

// The part of application data that follows the manufacturer data header (DIF 0Fh or 1Fh); empty without one
ByteView manufacturer_data(std::span<const uint8_t> data);
// First error byte of an application error, for the data that comes with that result; 0 (unspecified error) if
// the meter sent none (EN 13757-3:2018, Table 21)
uint8_t application_error_code(std::span<const uint8_t> data);

struct MBusReceiveMeta {
  // NAN: the source does not provide the value
  float rssi{NAN};
  float freq_offset{NAN};
  float lqi{NAN};
};

#ifdef USE_MBUS_RADIO
// Longest packet of a radio: a format A frame with L = 255 and its CRCs, "3 out of 6" encoded for mode T
static constexpr size_t MBUS_MAX_RADIO_PACKET_SIZE = 435;

// What the packet queue holds in front of the bytes of a packet
struct PendingRadioPacket {
  uint16_t length;
  MBusReceiveMeta meta;
};

// Bytes of the packet queue. An empty queue has to take the longest packet.
static constexpr size_t MBUS_RADIO_QUEUE_SIZE = 512;
static_assert(sizeof(PendingRadioPacket) + MBUS_MAX_RADIO_PACKET_SIZE <= MBUS_RADIO_QUEUE_SIZE);

// What an instance with a radio needs to receive. Code generation sets it up for those instances only.
struct MBusRadioState {
  // Packets waiting for loop(), each a PendingRadioPacket followed by its bytes. Holds one packet of the
  // longest kind or several of the usual ones.
  StaticRingBuffer<uint8_t, MBUS_RADIO_QUEUE_SIZE> pending_packets;
};
#endif

struct MBusUserData {
  uint8_t ci{0};
  const uint8_t *data{nullptr};
  size_t length{0};
  bool has_meter_address{false};
  std::array<uint8_t, 8> meter_address{};
  // Authentication and Fragmentation Sublayer in front of the transport layer, if the datagram has one
  bool has_afl{false};
  afl_codec::Afl afl;
  // The data was behind an encrypted Extended Link Layer
  bool link_layer_decrypted{false};
  // Received by radio, where anybody can send a recorded datagram again
  bool wireless{false};
};

// What the application layer made of one datagram
struct MBusApplicationResult {
  MBusResult result{MBusResult::MBUS_RESULT_NOT_DECODED};
  // CI field that data belongs to
  uint8_t ci{0};
  // Everything behind the last header that could be read. Points into the datagram or into one of the buffers.
  std::span<const uint8_t> data{};
  // The long header names another meter than the one this instance selected
  bool other_meter{false};
};

// Longest data one layer of a datagram can hold
static constexpr size_t MBUS_MAX_PLAIN_SIZE = 256;

// What the link layer and the application layer of a datagram decrypt to. The datagram itself stays as it was
// received. One for all instances: they are in use within one loop() call only.
struct MBusPlainBuffers {
  std::array<uint8_t, MBUS_MAX_PLAIN_SIZE> link;
  std::array<uint8_t, MBUS_MAX_PLAIN_SIZE> application;
};

// FCB of the next REQ_UD2 and of the next SND_UD to one meter: one per direction (EN 13757-2:2018, 5.7.7)
struct MBusWiredFcb {
  bool req : 1 {true};
  bool snd : 1 {true};
  // A SND_UD may have reached the meter without a valid answer: which FCB the meter takes for new is not known
  bool snd_uncertain : 1 {false};
  // Nothing is known of the meter's bit of a direction: no SND_NKE reached it and it answered no datagram of that
  // direction since boot, or since the port found this meter
  bool req_unknown : 1 {true};
  bool snd_unknown : 1 {true};
  // WiredPort::meter_generation() the bits belong to
  uint8_t generation{0};
};

// What the instances on one UART or one reader share beyond a meter
struct MBusWiredBus {
  // The bits of the meter whose selection was acknowledged last, with a quiet line behind the acknowledge: the one
  // that answers at 253. Null when it is not known: after any other outcome of a selection, after an answer to a
  // SND_NKE to 253, and when the port found another meter.
  MBusWiredFcb *selected{nullptr};
};

// What an instance with a decryption_key needs to decrypt. Code generation sets it up for those instances only.
struct MBusSecurityState {
  // Wiped in setup(): the two contexts keep their own form of the key
  std::array<uint8_t, 16> key;
  // Reused for every datagram
  Aes128CbcDecryptor decryptor;
  // Derives the keys of security mode 7
  Aes128Cmac cmac;
  // Message counter of the last datagram of the meter whose MAC was right, radio only
  uint32_t last_counter{0};
  bool has_last_counter{false};
};

enum class MBusRecordFunction : uint8_t {
  MBUS_RECORD_FUNCTION_INSTANTANEOUS,
  MBUS_RECORD_FUNCTION_MAXIMUM,
  MBUS_RECORD_FUNCTION_MINIMUM,
  MBUS_RECORD_FUNCTION_VALUE_DURING_ERROR,
};

// Name of a function field, for the record dump and for dump_config()
const LogString *mbus_record_function_to_str(MBusRecordFunction function);

struct MBusRecord {
  // The small fields stand at the end, so that the struct has no gaps
  size_t pos{0};
  // The spans and decoded point into the payload being parsed or into buffers of the parser: valid while the
  // listener is called
  std::span<const uint8_t> dife;
  // The combinable VIFEs: without the one that belongs to the VIF itself
  std::span<const uint8_t> vife;
  // Plain text VIF as transmitted, last character first
  std::span<const uint8_t> custom_vif;
  uint64_t storage{0};
  const LogString *data_type{nullptr};
  const uint8_t *raw_data{nullptr};  // points into the payload being parsed
  size_t raw_length{0};
  // Text, date or time of a record that is no number, or "invalid"
  StringRef decoded;
  int64_t raw_value{0};
  double value{0.0};
  // A date or a date and time in seconds since 1970-01-01, the time of the meter taken as it is
  int64_t timestamp{0};
  uint32_t tariff{0};
  uint32_t subunit{0};
  uint16_t vif_ext{0};
  uint8_t dif{0};
  uint8_t vif_raw{0};
  uint8_t vif{0};
  MBusRecordFunction function{MBusRecordFunction::MBUS_RECORD_FUNCTION_INSTANTANEOUS};
  bool has_vif_ext{false};
  bool has_raw_value{false};
  bool has_value{false};
  bool has_timestamp{false};
  // raw_value was sent as BCD, with two digits in each byte of raw_data
  bool bcd{false};
};

// Fields of MBusRecordKey that a record has to match besides DIF and VIF
static constexpr uint8_t MBUS_RECORD_KEY_FUNCTION = 1 << 0;

// The record a configured sensor asks for. Code generation writes one per sensor into the function of its hub.
struct MBusRecordKey {
  uint32_t storage{0};
  uint32_t tariff{0};
  uint32_t subunit{0};
  uint16_t vif_ext{0};
  uint8_t dif{0};
  uint8_t vif{0};
  MBusRecordFunction function{MBusRecordFunction::MBUS_RECORD_FUNCTION_INSTANTANEOUS};
  uint8_t fields{0};
  uint8_t vife_count{0};
  // The combinable VIFEs of the record, all of them: they change what the value means (EN 13757-3:2018, 6.4.6).
  // A record has at most 10 VIFEs (6.4.1).
  std::array<uint8_t, 10> vife{};
};

bool record_matches(const MBusRecord &record, const MBusRecordKey &key);
// The lines of a key below the line of its sensor in dump_config()
void dump_record_key(const char *tag, const MBusRecordKey &key);

// Wireless instances only listen; their update interval stays at the PollingComponent default "never".
class MBusComponent final : public PollingComponent
#ifdef USE_MBUS_CC1101
    ,
                            public cc1101::CC1101Listener
#endif
#ifdef USE_MBUS_SX126X
    ,
                            public sx126x::SX126xListener
#endif
#ifdef USE_MBUS_SX127X
    ,
                            public sx127x::SX127xListener
#endif
{
 public:
  // A datagram and up to two repetitions (EN 1434-3:2008, Annex D.2.1)
  static constexpr uint8_t WIRED_MAX_ATTEMPTS = 3;

#ifdef USE_MBUS_CC1101
  void set_radio_cc1101(cc1101::CC1101Component *radio) { this->radio_cc1101_ = radio; }
#endif
#ifdef USE_MBUS_SX126X
  void set_radio_sx126x(sx126x::SX126x *radio) { this->radio_sx126x_ = radio; }
#endif
#ifdef USE_MBUS_SX127X
  void set_radio_sx127x(sx127x::SX127x *radio) { this->radio_sx127x_ = radio; }
#endif
#ifdef USE_MBUS_WIRED
  void set_wired_port(WiredPort *port) { this->wired_port_ = port; }
  void set_wired_fcb(MBusWiredFcb *fcb) { this->wired_fcb_ = fcb; }
  void set_wired_bus(MBusWiredBus *bus) { this->wired_bus_ = bus; }
  void set_max_datagrams(uint8_t max_datagrams) { this->wired_max_datagrams_ = max_datagrams; }
  void set_primary_address(uint8_t primary_address) { this->wired_address_ = primary_address; }
#endif
  void set_secondary_address(uint64_t secondary_address) { this->secondary_address_ = secondary_address; }
  void set_meter_id(uint32_t meter_id) { this->meter_id_ = meter_id; }
  void set_dump_records(bool dump_records) { this->dump_records_enabled_ = dump_records; }
#ifdef USE_MBUS_COMPACT_FRAMES
  // Read compact frames with the formats learned from the full frames of this meter
  // records takes compact_frame_codec::MAX_RECORDS_SIZE bytes and may be shared by all instances
  void set_compact_formats(compact_frame_codec::FormatStore *formats, uint8_t *records) {
    this->compact_formats_ = formats;
    this->compact_records_ = records;
  }
#endif
#ifdef USE_MBUS_RECORD_PUBLISHER
  // The sensors of this instance: every one gets each record and says whether it took it
  HUB_PUBLISHER_RETURNING(bool, record, const MBusRecord &)
  HUB_PUBLISHER(dump, const char *)
#endif
  // Called for every valid datagram the instance accepts, once the component is done with it: result, CI field, the
  // datagram, its data (see MBusResponse), then RSSI, frequency offset and LQI, NAN where the source has
  // none.
  template<typename F> void add_on_receive_callback(F &&callback) {
    this->receive_callbacks_.add(std::forward<F>(callback));
  }
  // plain may be shared by all instances
  void set_decryption_key(MBusSecurityState *security, MBusPlainBuffers *plain, const std::array<uint8_t, 16> &key) {
    security->key = key;
    this->security_ = security;
    this->plain_ = plain;
  }
#ifdef USE_MBUS_RADIO
  // packet takes MBUS_MAX_RADIO_PACKET_SIZE bytes and may be shared by all instances
  void set_radio_state(MBusRadioState *radio, uint8_t *packet) {
    this->radio_ = radio;
    this->radio_packet_ = packet;
  }
#endif

  // One datagram to the meter of this instance, wired instances only. The return value tells whether it was
  // started; the callback gets the outcome. With a secondary address the selection is sent first.
  // max_retries: repetitions of the datagram if the answer is missing or invalid.
  // SND_NKE; resets the frame count bits
  MBusResult send_nke(uint8_t max_retries = WIRED_MAX_ATTEMPTS - 1, mbus_response_callback_t callback = nullptr,
                      void *context = nullptr);
  // REQ_UD2 without SND_NKE in front; does not read on at DIF 1Fh, the next call gets the next datagram.
  // parse_records: read the answer as records for the sensors; without, it is decrypted and goes to the callback.
  MBusResult request_ud2(uint8_t max_retries = WIRED_MAX_ATTEMPTS - 1, mbus_response_callback_t callback = nullptr,
                         void *context = nullptr, bool parse_records = true);
  // SND_UD; the answer is an acknowledge or RSP_UD. Repeat only what is harmless to do twice.
  MBusResult send_ud(uint8_t ci, const uint8_t *data, size_t length, uint8_t max_retries = 0,
                     mbus_response_callback_t callback = nullptr, void *context = nullptr);

  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  // After the UART (setup_priority::BUS) and before the radios (CC1101 at DATA, SX126x and SX127x at PROCESSOR)
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

#ifdef USE_MBUS_CC1101
  // CC1101 provides frequency offset and link quality indicator.
  void on_packet(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) override;
#endif
#if defined(USE_MBUS_SX126X) || defined(USE_MBUS_SX127X)
  // SX126x and SX127x provide the RSSI; their SNR exists for LoRa only, the FSK of wM-Bus has none (NAN or 0).
  void on_packet(std::span<const uint8_t> packet, float rssi, float snr) override;
#endif

 protected:
#ifdef USE_MBUS_CC1101
  cc1101::CC1101Component *radio_cc1101_{nullptr};
#endif
#ifdef USE_MBUS_SX126X
  sx126x::SX126x *radio_sx126x_{nullptr};
#endif
#ifdef USE_MBUS_SX127X
  sx127x::SX127x *radio_sx127x_{nullptr};
#endif
  // 0: not configured, the schema takes no address of 0
  uint32_t meter_id_{0};
  uint64_t secondary_address_{0};
  bool dump_records_enabled_{false};
  // Status byte of the last header, to log changes only
  uint8_t last_status_{0};
  LazyCallbackManager<void(MBusResult, uint8_t, ByteView, ByteView, float, float, float)> receive_callbacks_;

  // Only an instance with a decryption_key has one
  MBusSecurityState *security_{nullptr};
  MBusPlainBuffers *plain_{nullptr};

#ifdef USE_MBUS_WIRED
  WiredPort *wired_port_{nullptr};
  // Set by the record parser on DIF 1Fh: the meter has more datagrams (EN 13757-3:2018, 6.5)
  bool more_records_follow_{false};
  bool wired_parse_records_{true};
  bool wired_datagram_reported_{false};
  MBusWiredState wired_state_{MBusWiredState::MBUS_WIRED_STATE_IDLE};
  MBusWiredState wired_idle_next_state_{MBusWiredState::MBUS_WIRED_STATE_IDLE};
  MBusWiredState wired_retry_state_{MBusWiredState::MBUS_WIRED_STATE_IDLE};
  // Shared by the instances that talk to the same meter with the same address: it knows one sequence, whoever
  // sends
  MBusWiredFcb *wired_fcb_{nullptr};
  MBusWiredBus *wired_bus_{nullptr};
  MBusWiredOperation wired_operation_{MBusWiredOperation::MBUS_WIRED_OPERATION_READOUT};
  uint8_t wired_max_attempts_{WIRED_MAX_ATTEMPTS};
  // WiredPort::meter_generation() at the first datagram of the dialogue
  uint8_t wired_meter_generation_{0};
  bool wired_meter_bound_{false};
  MBusResult wired_failure_result_{MBusResult::MBUS_RESULT_NO_RESPONSE};
  // Start of the wait for a quiet line
  uint32_t wired_quiet_start_{0};
  mbus_response_callback_t wired_callback_{nullptr};
  void *wired_callback_context_{nullptr};
  // SND_UD datagram, kept for its repetitions
  std::array<uint8_t, wired_datagram_codec::LONG_DATAGRAM_MAX_SIZE> wired_tx_buffer_{};
  size_t wired_tx_size_{0};
  // Address of the link layer datagrams: the primary address, or 253 for a meter selected by its secondary
  // address
  uint8_t wired_address_{wired_datagram_codec::ADDRESS_SELECTED};
  uint8_t wired_nke_count_{0};
  uint8_t wired_max_datagrams_{8};
  uint8_t wired_datagram_count_{0};
  uint8_t wired_attempts_left_{0};
  const LogString *wired_failure_reason_{nullptr};
#endif

#ifdef USE_MBUS_RADIO
  // Wireless link layer, only built for a configuration that has a radio as a source
  MBusRadioState *radio_{nullptr};
  // The packet loop() is working on. The frame is decoded and freed of its CRCs in place.
  uint8_t *radio_packet_{nullptr};

  // The radio callbacks only enqueue; the heavy parsing runs in loop().
  void enqueue_packet_(std::span<const uint8_t> packet, const MBusReceiveMeta &meta);
  // Moves the oldest packet of the queue to the packet buffer
  PendingRadioPacket dequeue_packet_();

  void parse_c_mode_(std::span<uint8_t> packet, const MBusReceiveMeta &meta);
  void parse_t_mode_(std::span<uint8_t> packet, const MBusReceiveMeta &meta);
  bool wireless_frame_wanted_(std::span<const uint8_t> frame) const;
  void handle_wireless_link_frame_(std::span<const uint8_t> frame, const MBusReceiveMeta &meta);
#endif
  void handle_user_data_(const MBusUserData &received, MBusApplicationResult *out);
  void handle_transport_header_(const MBusUserData &user_data, size_t header_offset, MBusApplicationResult *out);
  // The data behind the header of a full or compact frame; check_bytes is the number of bytes in front of
  // it that verify a decryption. False if the data was not read to its end.
  bool process_application_data_(std::span<const uint8_t> payload, uint8_t ci, size_t check_bytes);
  bool reads_compact_frames_() const;
#ifdef USE_MBUS_COMPACT_FRAMES
  bool process_compact_frame_(const uint8_t *data, size_t length);
  void learn_compact_format_(std::span<const uint8_t> payload);
  // Only instances with compact_frames have one
  compact_frame_codec::FormatStore *compact_formats_{nullptr};
  // Room for the records of the compact frame that is being read
  uint8_t *compact_records_{nullptr};
#endif
  void report_received_(MBusResult result, uint8_t ci, std::span<const uint8_t> x, std::span<const uint8_t> data,
                        const MBusReceiveMeta &meta);
  void log_status_change_(uint8_t status);
  // A problem with the key comes back with every datagram of a meter: a warning the first time, a debug line
  // after that, until a datagram is decrypted or another meter has the problem
  void log_key_problem_(const MBusUserData &user_data, uint8_t kind, const LogString *message);
  // With a key configured, data that came without encryption and without authentication is not read
  bool reject_unprotected_(const MBusUserData &user_data);
  uint8_t key_problems_{0};
  uint32_t key_problem_meter_{0};
  void init_decryptor_();
  bool decrypt_mode_5_(const MBusUserData &user_data, size_t payload_offset, size_t encrypted_length,
                       uint8_t access_number, uint8_t *out);
  bool decrypt_mode_7_(const MBusUserData &user_data, size_t payload_offset, size_t encrypted_length,
                       uint8_t key_derivation, const uint8_t *counter, uint8_t *out, bool *authenticated);
  // Calls callback(const MBusRecord &) for every record; defined and only used in records.cpp
  // False if the records end early
  template<typename F> bool parse_records_(std::span<const uint8_t> payload, F &&callback);
  // False if the records end early
  bool process_records_(std::span<const uint8_t> payload);
  bool is_wired_() const {
#ifdef USE_MBUS_WIRED
    return this->wired_port_ != nullptr;
#else
    return false;
#endif
  }
  void publish_record_(const MBusRecord &record) const;
  // Whether the datagram in progress is to be read as records; a wired answer may be wanted as it is
  // False for a radio instance without meter_id, which reads every meter in range
  bool single_meter_() const { return this->is_wired_() || this->meter_id_ != 0; }
  bool records_wanted_() const {
#ifdef USE_MBUS_WIRED
    return !this->is_wired_() || this->wired_records_expected_();
#else
    return true;
#endif
  }
#ifdef USE_MBUS_WIRED
  void loop_wired_();
  void handle_wired_link_datagram_(const wired_datagram_codec::Datagram &datagram, MBusApplicationResult *out);
  void start_wired_readout_();
  void send_wired_(const uint8_t *data, size_t size, size_t max_response_size, uint32_t now);
  void send_wired_short_(uint8_t control, size_t max_response_size, uint32_t now);
  void wired_begin_datagram_(MBusWiredState send_state, uint8_t attempts);
  // False while the port is not ready for the next datagram; ends the dialogue if it cannot get ready
  bool wired_prepare_(uint32_t now);
  // What follows SND_NKE of a readout
  void wired_after_nke_(bool acknowledged);
  void wired_warn_unknown_fcb_(bool snd);
  // Starts the FCB bits anew if the port found another meter
  void wired_sync_fcb_();
  // Takes over what SND_NKE did to the FCB bits of the meter, if it got it
  void wired_note_nke_(bool acknowledged, bool answered);
  void wired_next_fcb_();
  // log_bytes: the log line shows what was received
  void retry_wired_(const LogString *reason, MBusResult result, bool log_bytes = true);
  bool wired_quiet_wait_over_(uint32_t now);
  // app_result: what the application layer made of the datagram in the receiver, if it got that far
  void finish_wired_dialogue_(MBusResult result, const MBusApplicationResult *app_result = nullptr);
  // on_receive for the datagram in the receiver, once per datagram
  void report_wired_datagram_(MBusResult result, uint8_t ci, std::span<const uint8_t> data);
  // The same for a datagram that is an acknowledge or not what was asked for
  void report_wired_link_datagram_();
  bool wired_records_expected_() const;
  MBusResult start_wired_operation_(MBusWiredOperation operation, uint8_t attempts, mbus_response_callback_t callback,
                                    void *context);
  MBusResult wired_available_() const;
  void wired_wait_idle_(MBusWiredState next_state);
#endif
};

}  // namespace esphome::mbus
