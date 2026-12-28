#include "givenergy_bms.h"

#include <algorithm>
#include <cinttypes>

#include "esphome/core/log.h"

namespace esphome {
namespace givenergy_bms {

static const char *const TAG = "givenergy_bms";

#ifdef USE_SWITCH
void AllowSwitch::write_state(bool state) {
  if (this->charge_) {
    this->parent_->set_allow_charge(state);
  } else {
    this->parent_->set_allow_discharge(state);
  }
  this->publish_state(state);
}
#endif

void GivEnergyBms::setup() {
  if (this->flow_control_pin_ != nullptr) {
    this->flow_control_pin_->setup();
    this->flow_control_pin_->digital_write(false);
  }
  const uint32_t now = millis();
  // Fast block and cells are due straight away; the rest soon after.
  this->last_fast_req_ = now - this->fast_interval_;
  this->last_cells_req_ = now - this->cells_interval_;
  this->last_summary_req_ = now - this->summary_interval_ + 1000;
  this->last_info_req_ = now - this->info_interval_ + 1500;

#ifdef USE_SWITCH
  for (auto *sw : {this->allow_charge_switch_, this->allow_discharge_switch_}) {
    if (sw == nullptr)
      continue;
    auto initial = sw->get_initial_state_with_restore_mode();
    const bool state = initial.has_value() ? *initial : false;
    if (sw == this->allow_charge_switch_) {
      this->allow_charge_ = state;
    } else {
      this->allow_discharge_ = state;
    }
    sw->publish_state(state);
  }
#endif

#ifdef USE_GIVENERGY_BMS_CAN
  if (this->canbus_ != nullptr) {
    this->canbus_->add_frame_callback([this](const canbus::CanFrame &frame) {
      if (!frame.use_extended_id && frame.can_id == 0x305) {
        this->last_inverter_heartbeat_ = millis();
        this->inverter_heartbeat_seen_ = true;
      }
    });
  }
#endif
}

void GivEnergyBms::dump_config() {
  ESP_LOGCONFIG(TAG,
                "GivEnergy BMS (inverter port):\n"
                "  Slave address: %u\n"
                "  Fast block: HR17..%u every %" PRIu32 " ms\n"
                "  Cells every %" PRIu32 " ms, summary every %" PRIu32 " ms, info every %" PRIu32 " ms\n"
                "  Reply timeout: %" PRIu32 " ms, stale after %" PRIu32 " ms",
                this->address_, 16 + this->fast_count_, this->fast_interval_, this->cells_interval_,
                this->summary_interval_, this->info_interval_, this->reply_timeout_, this->stale_timeout_);
  LOG_PIN("  Flow control pin: ", this->flow_control_pin_);
  ESP_LOGCONFIG(TAG,
                "  Limits: %u cells, charge %.1f A / %.3f V per cell, discharge %.1f A / %.3f V per cell\n"
                "  Charge taper %u..%u mV (resume %u), discharge taper %u..%u mV (resume %u)\n"
                "  Charge %.1f..%.1f C (full current from %.1f C), discharge %.1f..%.1f C\n"
                "  Use pack limits: %s, force charge on empty: %s",
                this->cfg_.cells, this->cfg_.max_charge_current_a, this->cfg_.charge_voltage_per_cell,
                this->cfg_.max_discharge_current_a, this->cfg_.discharge_voltage_per_cell,
                this->cfg_.charge_taper_start_mv, this->cfg_.charge_stop_mv, this->cfg_.charge_resume_mv,
                this->cfg_.discharge_taper_start_mv, this->cfg_.discharge_stop_mv, this->cfg_.discharge_resume_mv,
                this->cfg_.charge_min_temp_c, this->cfg_.charge_max_temp_c, this->cfg_.charge_full_temp_c,
                this->cfg_.discharge_min_temp_c, this->cfg_.discharge_max_temp_c, YESNO(this->cfg_.use_pack_limits),
                YESNO(this->cfg_.force_charge_on_empty));
#ifdef USE_GIVENERGY_BMS_CAN
  ESP_LOGCONFIG(TAG, "  Pylon CAN output: %s, every %" PRIu32 " ms, silent after %" PRIu32 " ms without data",
                this->canbus_ != nullptr ? "yes" : "no", this->can_interval_, this->can_silence_timeout_);
#else
  ESP_LOGCONFIG(TAG, "  Pylon CAN output: not configured");
#endif
  LOG_UPDATE_INTERVAL(this);
}

// ------------------------------------------------------------------ bus master

void GivEnergyBms::loop() {
  const uint32_t now = millis();

  // Collect whatever arrived; only keep it while a reply is expected.
  uint8_t byte;
  while (this->available() > 0 && this->read_byte(&byte)) {
    if (this->phase_ != Phase::WAIT_REPLY)
      continue;
    if (this->rx_len_ >= sizeof(this->rx_)) {
      // Too much noise: keep the newest half.
      const size_t half = sizeof(this->rx_) / 2;
      memmove(this->rx_, this->rx_ + half, sizeof(this->rx_) - half);
      this->rx_len_ = sizeof(this->rx_) - half;
    }
    this->rx_[this->rx_len_++] = byte;
  }

  switch (this->phase_) {
    case Phase::WAIT_REPLY: {
      const proto::ParseResult res = proto::parse_response(this->req_, this->rx_, this->rx_len_);
      if (res.status == proto::ParseStatus::OK) {
        this->handle_reply_(now, res);
        this->phase_ = Phase::GAP;
        this->gap_start_ = now;
      } else if (res.status == proto::ParseStatus::EXCEPTION) {
        this->handle_exception_(res);
        this->phase_ = Phase::GAP;
        this->gap_start_ = now;
      } else if (now - this->sent_at_ > this->reply_timeout_) {
        this->handle_timeout_(now);
        this->phase_ = Phase::GAP;
        this->gap_start_ = now;
      }
      break;
    }
    case Phase::GAP:
      if (now - this->gap_start_ >= INTER_FRAME_GAP_MS)
        this->phase_ = Phase::IDLE;
      break;
    case Phase::IDLE:
      if (this->pick_next_request_(now))
        this->send_request_(now);
      break;
  }

  if (now - this->last_limits_ >= this->can_interval_) {
    this->last_limits_ = now;
    this->refresh_limits_(now);
#ifdef USE_GIVENERGY_BMS_CAN
    this->send_can_(now);
#endif
  }
}

bool GivEnergyBms::pick_next_request_(uint32_t now) {
  if (now - this->last_fast_req_ >= this->fast_interval_) {
    this->last_fast_req_ = now;
    this->kind_ = Kind::FAST;
    this->req_ = proto::Request{this->address_, 3, 17, this->fast_count_};
    return true;
  }
  const bool pack_present = this->data_ok_(now);
  // Until slots 2..5 have been looked at nothing above 0 A is sent, so do that first.
  if (pack_present && (!this->slots_checked_ || now - this->last_slot_req_ >= SLOT_RECHECK_MS)) {
    this->last_slot_req_ = now;
    this->kind_ = Kind::SLOT;
    this->req_ = proto::Request{this->next_slot_, 4, 0, 21};
    return true;
  }
  // Detail blocks go in the gaps between fast polls. Cells first: the limits depend on them.
  if (now - this->last_cells_req_ >= this->cells_interval_) {
    this->last_cells_req_ = now;
    this->kind_ = Kind::CELLS;
    this->req_ = proto::Request{this->address_, 4, 40, 20};
    return true;
  }
  if (now - this->last_summary_req_ >= this->summary_interval_) {
    this->last_summary_req_ = now;
    this->kind_ = Kind::SUMMARY;
    this->req_ = proto::Request{this->address_, 4, 21, 19};
    return true;
  }
  if (now - this->last_info_req_ >= this->info_interval_) {
    this->last_info_req_ = now;
    this->kind_ = Kind::INFO;
    this->req_ = proto::Request{this->address_, 4, 0, 21};
    return true;
  }
  return false;
}

void GivEnergyBms::send_request_(uint32_t now) {
  uint8_t frame[8];
  proto::build_read_request(this->req_, frame);
  this->rx_len_ = 0;
  if (this->flow_control_pin_ != nullptr)
    this->flow_control_pin_->digital_write(true);
  this->write_array(frame, sizeof(frame));
  this->flush();
  if (this->flow_control_pin_ != nullptr)
    this->flow_control_pin_->digital_write(false);
  this->sent_at_ = millis();
  this->phase_ = Phase::WAIT_REPLY;
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
  char hex[format_hex_pretty_size(8)];
  ESP_LOGVV(TAG, "TX %s", format_hex_pretty_to(hex, frame, sizeof(frame)));
#endif
}

void GivEnergyBms::handle_reply_(uint32_t now, const proto::ParseResult &res) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
  char hex[format_hex_pretty_size(sizeof(this->rx_))];
  ESP_LOGVV(TAG, "RX %s", format_hex_pretty_to(hex, this->rx_ + res.frame_offset, res.frame_len));
#endif
  if (this->kind_ == Kind::SLOT) {
    proto::PackData slot;
    proto::decode_input(slot, this->req_.start, res.data, res.data_len);
    this->slot_result_(proto::slot_occupied(slot));
    return;
  }
  if (this->consecutive_timeouts_ >= 3)
    ESP_LOGI(TAG, "Pack is answering again");
  this->consecutive_timeouts_ = 0;
  if (this->req_.function == 3) {
    proto::decode_holding(this->data_, this->req_.start, res.data, res.data_len);
    this->last_fast_ok_ = now;
    this->fast_timeouts_ = 0;
    if (!this->fast_ever_ok_) {
      this->fast_ever_ok_ = true;
      ESP_LOGI(TAG, "Pack answered HR17..%u%s", 16 + this->req_.count,
               this->req_.count >= 11 ? " (with its own charge/discharge limits)" : "");
    }
  } else {
    proto::decode_input(this->data_, this->req_.start, res.data, res.data_len);
    if (this->kind_ == Kind::CELLS)
      this->last_cells_ok_ = now;
    this->last_other_ok_ = now;
    this->other_ever_ok_ = true;
  }
}

void GivEnergyBms::slot_result_(bool occupied) {
  const uint8_t bit = 1u << this->next_slot_;
  if (occupied && !(this->occupied_slots_ & bit))
    ESP_LOGE(TAG, "A second pack answers at address %u. Only one pack is supported: limits held at 0 A", this->next_slot_);
  this->occupied_slots_ = occupied ? (this->occupied_slots_ | bit) : (this->occupied_slots_ & ~bit);
  this->slot_retries_ = 0;
  if (this->next_slot_ >= LAST_SLOT) {
    this->next_slot_ = FIRST_SLOT;
    this->slots_checked_ = true;
  } else {
    this->next_slot_++;
  }
}

void GivEnergyBms::restart_slot_scan_() {
  this->next_slot_ = FIRST_SLOT;
  this->slot_retries_ = 0;
  this->occupied_slots_ = 0;
  this->slots_checked_ = false;
}

void GivEnergyBms::handle_exception_(const proto::ParseResult &res) {
  if (this->kind_ == Kind::SLOT) {
    // Something is there and refused the read: treat it as a pack.
    this->slot_result_(true);
    return;
  }
  if (this->kind_ == Kind::FAST && this->fast_count_ > 9) {
    ESP_LOGW(TAG, "Pack refused HR17..27 (exception %u); reading HR17..25 only, without the pack's own limits",
             res.exception_code);
    this->fast_count_ = 9;
    return;
  }
  ESP_LOGW(TAG, "Exception %u for FC%u start %u count %u", res.exception_code, this->req_.function, this->req_.start,
           this->req_.count);
}

void GivEnergyBms::handle_timeout_(uint32_t now) {
  if (this->kind_ == Kind::SLOT) {
    // Normally the pack itself answers for empty slots. Bytes without a valid
    // reply may be two devices talking at once, so only true silence is empty.
    if (this->slot_retries_ < 2) {
      this->slot_retries_++;
    } else {
      this->slot_result_(this->rx_len_ > 8);  // 8 = an echo of our own request
    }
    return;
  }
  this->timeouts_++;
  this->consecutive_timeouts_++;
  // A timeout takes longer than the fast poll interval, so without this the
  // fast read would always be due again and starve every other request.
  if (this->kind_ == Kind::FAST)
    this->last_fast_req_ = now;
  if (this->kind_ == Kind::FAST && this->fast_count_ > 9 && !this->fast_ever_ok_) {
    // Some packs may ignore a read past HR25 instead of refusing it. Count a
    // missed HR17..27 read only while the pack is answering its FC4 reads, so a
    // pack that is off, unplugged or wired A/B the wrong way round never
    // triggers the fallback. Then fall back to the 9 registers the GivEnergy
    // inverter itself reads.
    const uint32_t alive_window = std::max<uint32_t>(this->stale_timeout_, this->cells_interval_ * 2 + 1000);
    const bool pack_alive = this->other_ever_ok_ && (now - this->last_other_ok_) <= alive_window;
    if (pack_alive) {
      this->fast_timeouts_++;
      if (this->fast_timeouts_ >= 8) {
        ESP_LOGW(TAG, "Pack answers other reads but not HR17..27; reading HR17..25 only (no pack limits)");
        this->fast_count_ = 9;
        this->fast_timeouts_ = 0;
      }
    } else {
      this->fast_timeouts_ = 0;
    }
  }
  if (this->consecutive_timeouts_ == 3) {
    ESP_LOGW(TAG, "No reply from the pack (3 requests in a row). Check wiring, A/B and the flow control pin.");
  }
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_DEBUG
  else if (this->rx_len_ > 0) {
    char hex[format_hex_pretty_size(sizeof(this->rx_))];
    ESP_LOGD(TAG, "Unparsed reply to FC%u start %u: %s", this->req_.function, this->req_.start,
             format_hex_pretty_to(hex, this->rx_, this->rx_len_));
  }
#endif
}

bool GivEnergyBms::data_ok_(uint32_t now) const {
  const uint32_t cells_stale = std::max<uint32_t>(10000, this->cells_interval_ * 5);
  return this->data_.have_fast && this->data_.have_cells && this->data_.have_summary && (now - this->last_fast_ok_) <= this->stale_timeout_ &&
         (now - this->last_cells_ok_) <= cells_stale;
}

void GivEnergyBms::refresh_limits_(uint32_t now) {
  const bool ok = this->data_ok_(now);
  if (!ok && this->online_)
    this->restart_slot_scan_();  // packs may be added or swapped while this one is off
  const bool was_safe = this->safety_.ok;
  const char *old_reason = this->safety_.reason;
  proto::SafetyInput in;
  in.fresh = ok;
  in.slots_checked = this->slots_checked_;
  in.extra_pack = this->occupied_slots_ != 0;
  proto::update_safety(this->safety_, this->data_, in, now);
  const bool safe = this->safety_.ok;
  if (safe) {
    this->last_data_ok_ = now;
    this->ever_ok_ = true;
    this->good_data_ = this->data_;
  }
  if (safe != was_safe || strcmp(old_reason, this->safety_.reason) != 0) {
    if (safe) {
      ESP_LOGI(TAG, "Safety checks passed");
    } else {
      ESP_LOGW(TAG, "Limits held at 0 A: %s", this->safety_.reason);
    }
  }
  if (ok != this->online_) {
    if (ok) {
      ESP_LOGI(TAG, "Pack online: %.2f V, %.2f A, SOC %u%%", this->data_.voltage_cV / 100.0f,
               this->data_.current_cA / 100.0f, this->data_.soc);
    } else {
      ESP_LOGW(TAG, "Pack data stale");
    }
  }
  this->online_ = ok;
  const proto::Limits prev = this->limits_;
  this->limits_ = proto::compute_limits(this->data_, this->cfg_, this->limit_state_, safe,
                                        this->allow_charge_, this->allow_discharge_);
  if (!safe) {
    this->limits_.charge_reason = this->safety_.reason;
    this->limits_.discharge_reason = this->safety_.reason;
  }
  if (strcmp(prev.charge_reason, this->limits_.charge_reason) != 0)
    ESP_LOGI(TAG, "Charge: %s (%.1f A)", this->limits_.charge_reason, this->limits_.charge_current_a);
  if (strcmp(prev.discharge_reason, this->limits_.discharge_reason) != 0)
    ESP_LOGI(TAG, "Discharge: %s (%.1f A)", this->limits_.discharge_reason, this->limits_.discharge_current_a);
  this->check_limit_exceeded_(now);
}

// The inverter is expected to obey the limits. Report it when it does not. The
// margin covers its own idle draw and ramping.
void GivEnergyBms::check_limit_exceeded_(uint32_t now) {
  static constexpr float MARGIN_A = 5.0f;
  static constexpr uint32_t HOLD_MS = 30000;
  const float i = this->data_.current_cA / 100.0f;
  const bool over = this->can_active_ && this->online_ &&
                    (i > this->limits_.charge_current_a + MARGIN_A || -i > this->limits_.discharge_current_a + MARGIN_A);
  if (!over) {
    this->limit_ok_at_ = now;
    this->limit_exceeded_ = false;
  } else if (!this->limit_exceeded_ && now - this->limit_ok_at_ >= HOLD_MS) {
    this->limit_exceeded_ = true;
    ESP_LOGE(TAG, "The inverter ignores the limits: %.1f A (allowed: charge %.1f A, discharge %.1f A)", i,
             this->limits_.charge_current_a, this->limits_.discharge_current_a);
  }
}

#ifdef USE_GIVENERGY_BMS_CAN
void GivEnergyBms::send_can_(uint32_t now) {
  if (this->canbus_ == nullptr)
    return;
  // Say nothing until the pack has been read properly once, and fall silent if
  // it stays unreadable: the Sofar then raises its own BMS comms fault.
  if (!this->ever_ok_ || (!this->safety_.ok && now - this->last_data_ok_ > this->can_silence_timeout_)) {
    if (this->can_active_)
      ESP_LOGW(TAG, "No trusted pack data for %" PRIu32 " ms: CAN output stopped", this->can_silence_timeout_);
    this->can_active_ = false;
    this->link_ok_ = false;
    return;
  }
  proto::CanFrameOut frames[6];
  const size_t n = proto::build_pylon_frames(this->good_data_, this->limits_, this->soc_source_,
                                             this->send_discharge_voltage_, frames);
  bool all_ok = true;
  for (size_t i = 0; i < n; i++) {
    const canbus::Error err = this->canbus_->send_data(frames[i].id, false, false, frames[i].data, frames[i].len);
    if (err != canbus::ERROR_OK)
      all_ok = false;
  }
  if (!this->can_active_) {
    ESP_LOGI(TAG, "CAN output started");
    this->link_bad_at_ = now;
    this->link_warned_at_ = now;
  }
  this->can_active_ = true;
  // Without an acknowledgement from another device the send queue fills up and
  // the next cycle fails, so several clean cycles prove the inverter receives.
  static constexpr uint32_t LINK_PROOF_MS = 5000;
  static constexpr uint32_t LINK_WARN_MS = 60000;
  if (!all_ok)
    this->link_bad_at_ = now;
  const bool link = now - this->link_bad_at_ >= LINK_PROOF_MS;
  if (link && !this->link_ok_)
    ESP_LOGI(TAG, "The inverter is receiving the CAN messages");
  if (link) {
    this->link_warned_at_ = now;
  } else if (this->link_ok_ || now - this->link_warned_at_ >= LINK_WARN_MS) {
    this->link_warned_at_ = now;
    ESP_LOGW(TAG, "Nobody acknowledges the CAN messages. Is the inverter on? Check CAN H/L and the 120 ohm resistor.");
  }
  this->link_ok_ = link;
}
#endif

// ------------------------------------------------------------------ publishing

#ifdef USE_TEXT_SENSOR
void GivEnergyBms::publish_text_(text_sensor::TextSensor *s, std::string &last, const std::string &value) {
  if (s == nullptr || (value == last && s->has_state()))
    return;
  last = value;
  s->publish_state(value);
}
#endif

void GivEnergyBms::update() {
  const proto::PackData &d = this->data_;
  const proto::Limits &L = this->limits_;
  const uint32_t now = millis();

#ifdef USE_SENSOR
  auto pub = [](sensor::Sensor *s, float v) {
    if (s != nullptr)
      s->publish_state(v);
  };
  auto pub_nan = [](sensor::Sensor *s) {
    if (s != nullptr && !std::isnan(s->get_state()))
      s->publish_state(NAN);
  };
  if (d.have_fast && this->online_) {
    pub(this->voltage_sensor_, d.voltage_cV / 100.0f);
    pub(this->current_sensor_, d.current_cA / 100.0f);
    pub(this->power_sensor_, (d.voltage_cV / 100.0f) * (d.current_cA / 100.0f));
    pub(this->state_of_charge_sensor_, d.soc);
    pub(this->temperature_sensor_, d.temperature_C);
    pub(this->status_bits_sensor_, d.status);
    pub(this->alarm_bits_sensor_, d.alarms);
    pub(this->pack_current_limit_sensor_, d.limit_cA / 100.0f);
    if (d.have_pack_limits) {
      pub(this->pack_charge_limit_sensor_, d.charge_limit_cA / 100.0f);
      pub(this->pack_discharge_limit_sensor_, d.discharge_limit_cA / 100.0f);
    }
  } else {
    pub_nan(this->voltage_sensor_);
    pub_nan(this->current_sensor_);
    pub_nan(this->power_sensor_);
    pub_nan(this->state_of_charge_sensor_);
  }
  if (d.have_cells && this->online_) {
    for (int i = 0; i < 16; i++)
      pub(this->cell_sensors_[i], d.cell_mV[i] / 1000.0f);
    pub(this->cell_voltage_max_sensor_, d.cell_max_mV / 1000.0f);
    pub(this->cell_voltage_min_sensor_, d.cell_min_mV / 1000.0f);
    pub(this->cell_voltage_delta_sensor_, (d.cell_max_mV - d.cell_min_mV) / 1000.0f);
    pub(this->temperature_max_sensor_, d.temp_max_dC / 10.0f);
    pub(this->temperature_min_sensor_, d.temp_min_dC / 10.0f);
  }
  if (d.have_summary) {
    pub(this->bms_state_of_charge_sensor_, d.bms_soc);
    pub(this->state_of_health_sensor_, proto::pack_soh(d));
    pub(this->full_capacity_sensor_, d.full_cAh / 100.0f);
    pub(this->design_capacity_sensor_, d.design_cAh / 100.0f);
    pub(this->remaining_capacity_sensor_, d.remaining_cAh / 100.0f);
    pub(this->cycles_sensor_, d.cycles);
  }
  if (d.have_info) {
    for (int i = 0; i < 5; i++) {
      if (d.sensor_temp_dC[i] != proto::NO_SENSOR_DC)
        pub(this->sensor_temperature_sensors_[i], d.sensor_temp_dC[i] / 10.0f);
    }
  }
  pub(this->charge_current_limit_sensor_, L.charge_current_a);
  pub(this->discharge_current_limit_sensor_, L.discharge_current_a);
  pub(this->charge_voltage_limit_sensor_, L.charge_voltage_v);
  pub(this->discharge_voltage_limit_sensor_, L.discharge_voltage_v);
  pub(this->poll_timeouts_sensor_, this->timeouts_);
#endif

#ifdef USE_BINARY_SENSOR
  auto bin = [](binary_sensor::BinarySensor *s, bool v) {
    if (s != nullptr)
      s->publish_state(v);
  };
  bin(this->online_binary_sensor_, this->online_);
  bin(this->charge_ready_binary_sensor_, this->online_ && (d.status & proto::STATUS_CHARGE_READY));
  bin(this->discharge_ready_binary_sensor_, this->online_ && (d.status & proto::STATUS_DISCHARGE_READY));
  bin(this->charging_binary_sensor_, this->online_ && d.current_cA > 0);
  bin(this->charge_enabled_binary_sensor_, L.charge_enable);
  bin(this->discharge_enabled_binary_sensor_, L.discharge_enable);
  bin(this->force_charge_binary_sensor_, L.force_charge);
  bin(this->alarm_full_binary_sensor_, d.alarms & proto::ALARM_FULL);
  bin(this->alarm_empty_binary_sensor_, d.alarms & proto::ALARM_EMPTY);
  bin(this->alarm_overcurrent_binary_sensor_, d.alarms & proto::ALARM_DISCHARGE_OVERCURRENT);
  bin(this->alarm_temperature_binary_sensor_, d.alarms & proto::ALARM_TEMPERATURE);
  bin(this->can_active_binary_sensor_, this->can_active_);
  bin(this->inverter_heartbeat_binary_sensor_,
      this->inverter_heartbeat_seen_ && (now - this->last_inverter_heartbeat_) < 10000);
  bin(this->inverter_link_binary_sensor_, this->link_ok_);
  bin(this->safety_block_binary_sensor_, !this->safety_.ok);
  bin(this->limit_exceeded_binary_sensor_, this->limit_exceeded_);
#endif

#ifdef USE_TEXT_SENSOR
  if (d.have_info)
    this->publish_text_(this->serial_number_text_sensor_, this->serial_number_last_, d.serial);
  if (d.have_summary)
    this->publish_text_(this->firmware_text_sensor_, this->firmware_last_, to_string(d.firmware));
  this->publish_text_(this->charge_state_text_sensor_, this->charge_state_last_, L.charge_reason);
  this->publish_text_(this->discharge_state_text_sensor_, this->discharge_state_last_, L.discharge_reason);
  this->publish_text_(this->safety_state_text_sensor_, this->safety_state_last_, this->safety_.reason);
#endif

  if (this->online_) {
    ESP_LOGD(TAG, "%.2f V %.2f A SOC %u%% | cells %u..%u mV | T %.1f..%.1f C | limits chg %.1f A dis %.1f A",
             d.voltage_cV / 100.0f, d.current_cA / 100.0f, d.soc, d.cell_min_mV, d.cell_max_mV, d.temp_min_dC / 10.0f,
             d.temp_max_dC / 10.0f, L.charge_current_a, L.discharge_current_a);
  }
  (void) now;
}

}  // namespace givenergy_bms
}  // namespace esphome
