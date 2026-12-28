#pragma once

#include <string>

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/components/uart/uart.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_GIVENERGY_BMS_CAN
#include "esphome/components/canbus/canbus.h"
#endif

#include "givenergy_proto.h"

namespace esphome {
namespace givenergy_bms {

#define GE_SENSOR(name) \
 protected: \
  sensor::Sensor *name##_sensor_{nullptr}; \
\
 public: \
  void set_##name##_sensor(sensor::Sensor *s) { this->name##_sensor_ = s; }

#define GE_BINARY_SENSOR(name) \
 protected: \
  binary_sensor::BinarySensor *name##_binary_sensor_{nullptr}; \
\
 public: \
  void set_##name##_binary_sensor(binary_sensor::BinarySensor *s) { this->name##_binary_sensor_ = s; }

#define GE_TEXT_SENSOR(name) \
 protected: \
  text_sensor::TextSensor *name##_text_sensor_{nullptr}; \
  std::string name##_last_; \
\
 public: \
  void set_##name##_text_sensor(text_sensor::TextSensor *s) { this->name##_text_sensor_ = s; }

class GivEnergyBms;

#ifdef USE_SWITCH
class AllowSwitch : public switch_::Switch, public Parented<GivEnergyBms> {
 public:
  explicit AllowSwitch(bool charge) : charge_(charge) {}

 protected:
  void write_state(bool state) override;
  bool charge_;
};
#endif

class GivEnergyBms : public PollingComponent, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // ---- configuration (codegen)
  void set_address(uint8_t address) { this->address_ = address; }
  void set_flow_control_pin(GPIOPin *pin) { this->flow_control_pin_ = pin; }
#ifdef USE_GIVENERGY_BMS_CAN
  void set_canbus(canbus::Canbus *canbus) { this->canbus_ = canbus; }
#endif
  void set_fast_poll_interval(uint32_t ms) { this->fast_interval_ = ms; }
  void set_cells_poll_interval(uint32_t ms) { this->cells_interval_ = ms; }
  void set_summary_poll_interval(uint32_t ms) { this->summary_interval_ = ms; }
  void set_info_poll_interval(uint32_t ms) { this->info_interval_ = ms; }
  void set_reply_timeout(uint32_t ms) { this->reply_timeout_ = ms; }
  void set_stale_timeout(uint32_t ms) { this->stale_timeout_ = ms; }
  void set_can_silence_timeout(uint32_t ms) { this->can_silence_timeout_ = ms; }
  void set_can_interval(uint32_t ms) { this->can_interval_ = ms; }
  void set_read_pack_limits(bool v) { this->fast_count_ = v ? 11 : 9; }
  void set_soc_source(proto::SocSource s) { this->soc_source_ = s; }
  void set_send_discharge_voltage(bool v) { this->send_discharge_voltage_ = v; }

  void set_cells(uint8_t v) { this->cfg_.cells = v; }
  void set_max_charge_current(float v) { this->cfg_.max_charge_current_a = v; }
  void set_max_discharge_current(float v) { this->cfg_.max_discharge_current_a = v; }
  void set_charge_voltage_per_cell(float v) { this->cfg_.charge_voltage_per_cell = v; }
  void set_discharge_voltage_per_cell(float v) { this->cfg_.discharge_voltage_per_cell = v; }
  void set_charge_taper_start(uint16_t mv) { this->cfg_.charge_taper_start_mv = mv; }
  void set_charge_stop(uint16_t mv) { this->cfg_.charge_stop_mv = mv; }
  void set_charge_resume(uint16_t mv) { this->cfg_.charge_resume_mv = mv; }
  void set_discharge_taper_start(uint16_t mv) { this->cfg_.discharge_taper_start_mv = mv; }
  void set_discharge_stop(uint16_t mv) { this->cfg_.discharge_stop_mv = mv; }
  void set_discharge_resume(uint16_t mv) { this->cfg_.discharge_resume_mv = mv; }
  void set_charge_min_temperature(float c) { this->cfg_.charge_min_temp_c = c; }
  void set_charge_full_temperature(float c) { this->cfg_.charge_full_temp_c = c; }
  void set_charge_max_temperature(float c) { this->cfg_.charge_max_temp_c = c; }
  void set_discharge_min_temperature(float c) { this->cfg_.discharge_min_temp_c = c; }
  void set_discharge_max_temperature(float c) { this->cfg_.discharge_max_temp_c = c; }
  void set_use_pack_limits(bool v) { this->cfg_.use_pack_limits = v; }
  void set_force_charge_on_empty(bool v) { this->cfg_.force_charge_on_empty = v; }

  // ---- runtime control
  void set_allow_charge(bool v) { this->allow_charge_ = v; }
  void set_allow_discharge(bool v) { this->allow_discharge_ = v; }
#ifdef USE_SWITCH
  void set_allow_charge_switch(AllowSwitch *s) { this->allow_charge_switch_ = s; }
  void set_allow_discharge_switch(AllowSwitch *s) { this->allow_discharge_switch_ = s; }
#endif

  const proto::PackData &data() const { return this->data_; }
  const proto::Limits &limits() const { return this->limits_; }
  bool is_online() const { return this->online_; }
  bool is_safe() const { return this->safety_.ok; }

#ifdef USE_SENSOR
  void set_cell_voltage_sensor(uint8_t index, sensor::Sensor *s) {
    if (index < 16)
      this->cell_sensors_[index] = s;
  }
  void set_sensor_temperature_sensor(uint8_t index, sensor::Sensor *s) {
    if (index < 5)
      this->sensor_temperature_sensors_[index] = s;
  }
  GE_SENSOR(voltage)
  GE_SENSOR(current)
  GE_SENSOR(power)
  GE_SENSOR(state_of_charge)
  GE_SENSOR(bms_state_of_charge)
  GE_SENSOR(state_of_health)
  GE_SENSOR(temperature)
  GE_SENSOR(temperature_max)
  GE_SENSOR(temperature_min)
  GE_SENSOR(cell_voltage_max)
  GE_SENSOR(cell_voltage_min)
  GE_SENSOR(cell_voltage_delta)
  GE_SENSOR(full_capacity)
  GE_SENSOR(design_capacity)
  GE_SENSOR(remaining_capacity)
  GE_SENSOR(cycles)
  GE_SENSOR(charge_current_limit)
  GE_SENSOR(discharge_current_limit)
  GE_SENSOR(charge_voltage_limit)
  GE_SENSOR(discharge_voltage_limit)
  GE_SENSOR(pack_current_limit)
  GE_SENSOR(pack_charge_limit)
  GE_SENSOR(pack_discharge_limit)
  GE_SENSOR(status_bits)
  GE_SENSOR(alarm_bits)
  GE_SENSOR(poll_timeouts)
#endif
#ifdef USE_BINARY_SENSOR
  GE_BINARY_SENSOR(online)
  GE_BINARY_SENSOR(charge_ready)
  GE_BINARY_SENSOR(discharge_ready)
  GE_BINARY_SENSOR(charging)
  GE_BINARY_SENSOR(charge_enabled)
  GE_BINARY_SENSOR(discharge_enabled)
  GE_BINARY_SENSOR(force_charge)
  GE_BINARY_SENSOR(alarm_full)
  GE_BINARY_SENSOR(alarm_empty)
  GE_BINARY_SENSOR(alarm_overcurrent)
  GE_BINARY_SENSOR(alarm_temperature)
  GE_BINARY_SENSOR(can_active)
  GE_BINARY_SENSOR(inverter_heartbeat)
  GE_BINARY_SENSOR(inverter_link)
  GE_BINARY_SENSOR(safety_block)
  GE_BINARY_SENSOR(limit_exceeded)
#endif
#ifdef USE_TEXT_SENSOR
  GE_TEXT_SENSOR(serial_number)
  GE_TEXT_SENSOR(firmware)
  GE_TEXT_SENSOR(charge_state)
  GE_TEXT_SENSOR(discharge_state)
  GE_TEXT_SENSOR(safety_state)
#endif

 protected:
  enum class Phase : uint8_t { IDLE, WAIT_REPLY, GAP };
  enum class Kind : uint8_t { FAST, INFO, SUMMARY, CELLS, SLOT };

  bool pick_next_request_(uint32_t now);
  void send_request_(uint32_t now);
  void handle_reply_(uint32_t now, const proto::ParseResult &res);
  void handle_exception_(const proto::ParseResult &res);
  void handle_timeout_(uint32_t now);
  bool data_ok_(uint32_t now) const;
  void slot_result_(bool occupied);
  void restart_slot_scan_();
  void refresh_limits_(uint32_t now);
  void check_limit_exceeded_(uint32_t now);
#ifdef USE_GIVENERGY_BMS_CAN
  void send_can_(uint32_t now);
#endif
#ifdef USE_TEXT_SENSOR
  void publish_text_(text_sensor::TextSensor *s, std::string &last, const std::string &value);
#endif

  // bus
  uint8_t address_{1};
  GPIOPin *flow_control_pin_{nullptr};
  Phase phase_{Phase::IDLE};
  Kind kind_{Kind::FAST};
  proto::Request req_{};
  uint8_t rx_[160]{};
  size_t rx_len_{0};
  uint32_t sent_at_{0};
  uint32_t gap_start_{0};
  static constexpr uint32_t INTER_FRAME_GAP_MS = 20;

  // schedule
  uint16_t fast_count_{11};
  uint32_t fast_interval_{250};
  uint32_t cells_interval_{2000};
  uint32_t summary_interval_{10000};
  uint32_t info_interval_{60000};
  uint32_t reply_timeout_{300};
  uint32_t last_fast_req_{0};
  uint32_t last_cells_req_{0};
  uint32_t last_summary_req_{0};
  uint32_t last_info_req_{0};

  // Other battery slots (Modbus addresses 2..5). Only one pack is supported.
  static constexpr uint8_t FIRST_SLOT = 2;
  static constexpr uint8_t LAST_SLOT = 5;
  static constexpr uint32_t SLOT_RECHECK_MS = 15000;
  uint8_t next_slot_{FIRST_SLOT};
  uint8_t slot_retries_{0};
  uint8_t occupied_slots_{0};  // bit n = address n
  bool slots_checked_{false};
  uint32_t last_slot_req_{0};

  // health
  uint32_t stale_timeout_{3000};
  uint32_t last_fast_ok_{0};
  uint32_t last_cells_ok_{0};
  uint32_t timeouts_{0};
  uint32_t consecutive_timeouts_{0};
  uint32_t fast_timeouts_{0};
  bool fast_ever_ok_{false};
  // Last successful reply to any FC4 read: proof the pack is present and wired,
  // so a missing HR17..27 reply means the pack ignores it, not that nobody is there.
  uint32_t last_other_ok_{0};
  bool other_ever_ok_{false};
  bool online_{false};

  // data and limits
  proto::PackData data_{};
  proto::PackData good_data_{};  // last readings that passed every check; the only ones sent to the inverter
  proto::SafetyState safety_{};
  bool limit_exceeded_{false};
  uint32_t limit_ok_at_{0};
  proto::LimitConfig cfg_{};
  proto::LimitState limit_state_{};
  proto::Limits limits_{};
  proto::SocSource soc_source_{proto::SocSource::INVERTER};
  // Off until switched on in Home Assistant (or restored by the switches).
  bool allow_charge_{false};
  bool allow_discharge_{false};
  uint32_t last_limits_{0};
#ifdef USE_SWITCH
  AllowSwitch *allow_charge_switch_{nullptr};
  AllowSwitch *allow_discharge_switch_{nullptr};
#endif

  // CAN
#ifdef USE_GIVENERGY_BMS_CAN
  canbus::Canbus *canbus_{nullptr};
#endif
  bool send_discharge_voltage_{false};
  uint32_t can_interval_{1000};
  uint32_t can_silence_timeout_{15000};
  uint32_t last_can_{0};
  uint32_t last_data_ok_{0};
  bool ever_ok_{false};
  bool can_active_{false};
  bool link_ok_{false};
  uint32_t link_bad_at_{0};
  uint32_t link_warned_at_{0};
  uint32_t last_inverter_heartbeat_{0};
  bool inverter_heartbeat_seen_{false};

#ifdef USE_SENSOR
  sensor::Sensor *cell_sensors_[16]{};
  sensor::Sensor *sensor_temperature_sensors_[5]{};
#endif
};

}  // namespace givenergy_bms
}  // namespace esphome
