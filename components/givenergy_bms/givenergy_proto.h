#pragma once
// GivEnergy LV battery (inverter port) protocol + Pylon LV CAN translation.
// Pure C++, no ESPHome dependencies, so it can be unit tested on a PC.
//
// Wire format (decoded from captures of a 5.2 kWh pack, cross-checked against
// Battery-Emulator's GivEnergy LV RS485 module):
//   Modbus RTU, 9600 8N1. FC3 replies are standard. FC4 replies echo the 2-byte
//   start address where standard Modbus puts a byte count.
//   FC3 holding 17..27 : clock, status, alarms, SOC, V, I, T, limits
//   FC4 input  0..20   : serial, temperature sensors
//   FC4 input 21..39   : packed bytes (cycles, voltages, current, capacities, SOC, firmware)
//   FC4 input 40..59   : 16 cells, temp max/min, cell max/min

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome {
namespace givenergy_bms {
namespace proto {

// ---------------------------------------------------------------- Modbus

inline uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

inline bool crc_ok(const uint8_t *frame, size_t len) {
  if (len < 4)
    return false;
  const uint16_t c = crc16(frame, len - 2);
  return frame[len - 2] == (c & 0xFF) && frame[len - 1] == (c >> 8);
}

inline uint16_t be16(const uint8_t *p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }
inline uint32_t be32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) << 24 | static_cast<uint32_t>(p[1]) << 16 | static_cast<uint32_t>(p[2]) << 8 | p[3];
}

struct Request {
  uint8_t slave{1};
  uint8_t function{3};
  uint16_t start{0};
  uint16_t count{0};
};

// Writes an 8-byte read request (FC3 or FC4). This code never builds a write.
inline size_t build_read_request(const Request &r, uint8_t out[8]) {
  out[0] = r.slave;
  out[1] = r.function;
  out[2] = r.start >> 8;
  out[3] = r.start & 0xFF;
  out[4] = r.count >> 8;
  out[5] = r.count & 0xFF;
  const uint16_t c = crc16(out, 6);
  out[6] = c & 0xFF;
  out[7] = c >> 8;
  return 8;
}

enum class ParseStatus { INCOMPLETE, OK, EXCEPTION };

struct ParseResult {
  ParseStatus status{ParseStatus::INCOMPLETE};
  size_t frame_offset{0};
  size_t frame_len{0};
  const uint8_t *data{nullptr};  // register bytes, big-endian
  size_t data_len{0};
  uint8_t exception_code{0};
};

// Finds the reply to `req` in buf[0..len). Bytes before it (line noise, the echo
// of our own request) are skipped. INCOMPLETE means: keep collecting bytes.
inline ParseResult parse_response(const Request &req, const uint8_t *buf, size_t len) {
  ParseResult res;
  bool may_complete = false;
  const size_t n2 = static_cast<size_t>(req.count) * 2;
  for (size_t i = 0; i + 2 <= len; i++) {
    if (buf[i] != req.slave)
      continue;
    const uint8_t fc = buf[i + 1];
    if (fc == (req.function | 0x80)) {
      if (i + 5 <= len) {
        if (crc_ok(buf + i, 5)) {
          res.status = ParseStatus::EXCEPTION;
          res.frame_offset = i;
          res.frame_len = 5;
          res.exception_code = buf[i + 2];
          return res;
        }
      } else {
        may_complete = true;
      }
      continue;
    }
    if (fc != req.function)
      continue;
    // Candidate layouts: [slave fc START_HI START_LO data CRC] (GivEnergy FC4)
    // and [slave fc BYTECOUNT data CRC] (standard).
    struct Cand {
      size_t len;
      size_t data_at;
      bool header_ok;
    } cands[2];
    int nc = 0;
    if (req.function == 4) {
      const bool echo = i + 4 <= len ? be16(buf + i + 2) == req.start : true;
      cands[nc++] = {6 + n2, 4, echo};
    }
    const bool bc = i + 3 <= len ? buf[i + 2] == n2 : true;
    cands[nc++] = {5 + n2, 3, bc};
    for (int k = 0; k < nc; k++) {
      if (!cands[k].header_ok)
        continue;
      if (i + cands[k].len > len) {
        may_complete = true;
        continue;
      }
      if (crc_ok(buf + i, cands[k].len)) {
        res.status = ParseStatus::OK;
        res.frame_offset = i;
        res.frame_len = cands[k].len;
        res.data = buf + i + cands[k].data_at;
        res.data_len = n2;
        return res;
      }
    }
  }
  (void) may_complete;
  return res;  // INCOMPLETE
}

// ---------------------------------------------------------------- pack data

// HR19 status bits (Battery-Emulator: bits 2,3,6,7 set in normal running;
// bits 0-1 = direction, 2 charging / 3 discharging). Captures show bit 7 then
// bit 6 setting within ~2 s of power-up.
static constexpr uint16_t STATUS_DISCHARGE_READY = 0x0080;
static constexpr uint16_t STATUS_CHARGE_READY = 0x0040;
// HR20 alarm bits (Battery-Emulator: bit 0 discharge over-current, bit 2 full /
// over-voltage, bit 3 empty / under-voltage, bits 4-7 temperature).
static constexpr uint16_t ALARM_DISCHARGE_OVERCURRENT = 0x0001;
static constexpr uint16_t ALARM_FULL = 0x0004;
static constexpr uint16_t ALARM_EMPTY = 0x0008;
static constexpr uint16_t ALARM_TEMPERATURE = 0x00F0;
static constexpr uint16_t ALARM_KNOWN = ALARM_DISCHARGE_OVERCURRENT | ALARM_FULL | ALARM_EMPTY | ALARM_TEMPERATURE;
static constexpr int16_t NO_SENSOR_DC = -2730;  // 0xF556, empty slot / no sensor

struct PackData {
  // FC3 holding 17..27
  bool have_fast{false};
  uint32_t clock{0};  // HR17 low, HR18 high
  uint16_t status{0};
  uint16_t alarms{0};
  uint16_t soc{0};
  uint16_t voltage_cV{0};
  int16_t current_cA{0};  // + = charging
  int16_t temperature_C{0};
  bool have_pack_limits{false};  // HR25..27 were read
  uint16_t limit_cA{0};          // HR25 (overall cap)
  uint16_t charge_limit_cA{0};   // HR26
  uint16_t discharge_limit_cA{0};  // HR27

  // FC4 0..20
  bool have_info{false};
  char serial[21]{};
  int16_t sensor_temp_dC[5]{};
  uint16_t present{0};

  // FC4 21..39
  bool have_summary{false};
  uint8_t cell_count{0};
  uint16_t cycles{0};
  uint16_t pack_mV{0};
  uint16_t cell_sum_mV{0};
  int32_t current_mA{0};
  uint32_t full_cAh{0};
  uint32_t design_cAh{0};
  uint32_t remaining_cAh{0};
  uint8_t bms_soc{0};
  uint16_t word28{0};
  uint16_t word32{0};
  uint16_t firmware{0};

  // FC4 40..59
  bool have_cells{false};
  uint16_t cell_mV[16]{};
  int16_t temp_max_dC{0};
  int16_t temp_min_dC{0};
  uint16_t cell_max_mV{0};
  uint16_t cell_min_mV{0};
};

// Decodes FC3 holding registers [start, start + len/2).
inline void decode_holding(PackData &d, uint16_t start, const uint8_t *data, size_t len) {
  bool saw_limits = false;
  for (size_t k = 0; k + 1 < len; k += 2) {
    const uint16_t addr = start + k / 2;
    const uint16_t v = be16(data + k);
    switch (addr) {
      case 17: d.clock = (d.clock & 0xFFFF0000u) | v; break;
      case 18: d.clock = (d.clock & 0x0000FFFFu) | static_cast<uint32_t>(v) << 16; break;
      case 19: d.status = v; break;
      case 20: d.alarms = v; break;
      case 21: d.soc = v; break;
      case 22: d.voltage_cV = v; break;
      case 23: d.current_cA = static_cast<int16_t>(v); break;
      case 24: d.temperature_C = static_cast<int16_t>(v); break;
      case 25: d.limit_cA = v; break;
      case 26: d.charge_limit_cA = v; saw_limits = true; break;
      case 27: d.discharge_limit_cA = v; break;
      default: break;
    }
  }
  if (start <= 21 && start + len / 2 > 23)
    d.have_fast = true;
  d.have_pack_limits = saw_limits;
}

// Decodes one of the three FC4 blocks. Returns false for an unknown block.
inline bool decode_input(PackData &d, uint16_t start, const uint8_t *p, size_t len) {
  if (start == 0 && len >= 42) {
    size_t n = 0;
    for (size_t i = 0; i < 20; i++) {
      const char c = static_cast<char>(p[i]);
      d.serial[n++] = (c >= 0x20 && c < 0x7F) ? c : ' ';
    }
    while (n > 0 && d.serial[n - 1] == ' ')
      n--;
    d.serial[n] = '\0';
    for (int i = 0; i < 5; i++)
      d.sensor_temp_dC[i] = static_cast<int16_t>(be16(p + 22 + 2 * i));
    d.present = be16(p + 32);
    d.have_info = true;
    return true;
  }
  if (start == 21 && len >= 38) {
    d.cell_count = p[0];
    d.cycles = be16(p + 1);
    d.pack_mV = be16(p + 5);
    d.cell_sum_mV = be16(p + 7);
    d.current_mA = static_cast<int32_t>(be32(p + 9));
    d.full_cAh = be32(p + 13);
    d.design_cAh = be32(p + 17);
    d.remaining_cAh = be32(p + 21);
    d.bms_soc = p[25];
    d.word28 = be16(p + 28);
    d.word32 = be16(p + 32);
    d.firmware = be16(p + 35);
    d.have_summary = true;
    return true;
  }
  if (start == 40 && len >= 40) {
    for (int i = 0; i < 16; i++)
      d.cell_mV[i] = be16(p + 2 * i);
    d.temp_max_dC = static_cast<int16_t>(be16(p + 32));
    d.temp_min_dC = static_cast<int16_t>(be16(p + 34));
    d.cell_max_mV = be16(p + 36);
    d.cell_min_mV = be16(p + 38);
    d.have_cells = true;
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- limits

struct LimitConfig {
  uint8_t cells{16};
  float max_charge_current_a{25.0f};
  float max_discharge_current_a{25.0f};
  float charge_voltage_per_cell{3.45f};     // 0x351 charge voltage limit = cells x this
  float discharge_voltage_per_cell{3.00f};  // 0x351 discharge voltage limit = cells x this
  uint16_t charge_taper_start_mv{3400};     // highest cell: start reducing charge current
  uint16_t charge_stop_mv{3550};            // highest cell: stop charging
  uint16_t charge_resume_mv{3380};          // highest cell: allow charging again after a stop
  uint16_t discharge_taper_start_mv{3100};  // lowest cell: start reducing discharge current
  uint16_t discharge_stop_mv{2950};         // lowest cell: stop discharging
  uint16_t discharge_resume_mv{3150};       // lowest cell: allow discharging again after a stop
  float charge_min_temp_c{2.0f};            // no charging below
  float charge_full_temp_c{10.0f};          // full charge current from this temperature up
  float charge_max_temp_c{45.0f};           // no charging above
  float discharge_min_temp_c{-10.0f};
  float discharge_max_temp_c{55.0f};
  bool use_pack_limits{true};       // also obey HR25/HR26/HR27 when the pack provides them
  bool force_charge_on_empty{false};  // 0x35C "charge immediately" once discharge stopped on low cell
};

// Absolute limits for a 16-cell LiFePO4 pack. The YAML validation enforces the
// same values; they are applied again here so no configuration can pass them.
static constexpr uint8_t PACK_CELLS = 16;
static constexpr float HARD_MAX_CURRENT_A = 100.0f;
static constexpr float HARD_MAX_CHARGE_V_PER_CELL = 3.55f;
static constexpr float HARD_MIN_DISCHARGE_V_PER_CELL = 2.80f;
static constexpr uint16_t HARD_CHARGE_STOP_MV = 3600;
static constexpr uint16_t HARD_DISCHARGE_STOP_MV = 2800;

struct LimitState {
  bool charge_latched{false};
  bool discharge_latched{false};
};

// Pylon 0x359 bits (byte 0 / byte 2): 1 over-voltage, 2 under-voltage,
// 3 over-temperature, 4 under-temperature, 7 discharge over-current.
// byte 1 / byte 3: bit 0 charge over-current, bit 3 system error / comms.
struct Limits {
  float charge_voltage_v{0};
  float discharge_voltage_v{0};
  float charge_current_a{0};
  float discharge_current_a{0};
  bool charge_enable{false};
  bool discharge_enable{false};
  bool force_charge{false};
  uint8_t protection[2]{};
  uint8_t warning[2]{};
  const char *charge_reason{"no data"};
  const char *discharge_reason{"no data"};
};

inline float clampf(float v, float lo, float hi) { return std::min(std::max(v, lo), hi); }

// ---------------------------------------------------------------- safety checks

// Largest honest difference seen in captures between HR22 and the sum of the
// cells (read up to 2 s apart, -22 A to +20 A) was 0.48 V.
static constexpr int32_t MAX_SUM_DIFF_mV = 2000;
static constexpr int32_t MAX_MINMAX_DIFF_mV = 10;

// The values may be well formed (CRC ok) and still be nonsense. Returns nullptr
// when the readings are sane and agree with each other, otherwise the reason.
// Needs the fast, cell and summary blocks.
inline const char *implausible(const PackData &d) {
  if (d.cell_count != PACK_CELLS)
    return "cell count is not 16";
  if (d.soc > 100)
    return "SOC out of range";
  uint32_t sum = 0;
  uint16_t vmax = 0, vmin = 0xFFFF;
  for (const uint16_t mv : d.cell_mV) {
    if (mv < 2000 || mv > 3900)
      return "cell voltage out of range";
    sum += mv;
    vmax = std::max(vmax, mv);
    vmin = std::min(vmin, mv);
  }
  if (std::abs(static_cast<int32_t>(vmax) - d.cell_max_mV) > MAX_MINMAX_DIFF_mV ||
      std::abs(static_cast<int32_t>(vmin) - d.cell_min_mV) > MAX_MINMAX_DIFF_mV)
    return "cell max/min do not match the cells";
  if (std::abs(static_cast<int32_t>(sum) - static_cast<int32_t>(d.voltage_cV) * 10) > MAX_SUM_DIFF_mV)
    return "cells do not add up to pack voltage";
  // An absent sensor reads -273.0 C.
  if (d.temp_max_dC < d.temp_min_dC || d.temp_min_dC < -400 || d.temp_max_dC > 1000)
    return "temperature out of range";
  if (d.current_cA > 20000 || d.current_cA < -20000)
    return "current out of range";
  return nullptr;
}

// Empty battery slots answer with present = 0 and a blank serial number.
inline bool slot_occupied(const PackData &slot) { return slot.present != 0 || slot.serial[0] != '\0'; }

// Everything that must hold before a limit above 0 A may be sent.
struct SafetyInput {
  bool fresh{false};           // fast and cell blocks are recent, summary has been read
  bool slots_checked{false};   // battery slots 2..5 have been looked at
  bool extra_pack{false};      // one of them holds a pack
};

struct SafetyState {
  bool ok{false};
  const char *reason{"no data"};
  // internal
  uint32_t clock{0};
  uint32_t clock_changed_at{0};
  bool clock_known{false};
  bool holding{false};
  uint32_t bad_at{0};
};

static constexpr uint32_t FROZEN_CLOCK_MS = 30000;  // HR17 normally ticks every second
static constexpr uint32_t RECOVERY_HOLD_MS = 10000;  // good data needed after a bad reading

inline void update_safety(SafetyState &s, const PackData &d, const SafetyInput &in, uint32_t now) {
  if (!in.fresh) {
    s.clock_known = false;
    s.ok = false;
    s.reason = "no data";
    return;
  }
  if (!s.clock_known || d.clock != s.clock) {
    s.clock = d.clock;
    s.clock_changed_at = now;
    s.clock_known = true;
  }
  const char *bad = nullptr;
  if (in.extra_pack)
    bad = "more than one pack found";
  else if (now - s.clock_changed_at > FROZEN_CLOCK_MS)
    bad = "pack data is frozen";
  else
    bad = implausible(d);
  if (bad != nullptr) {
    s.holding = true;
    s.bad_at = now;
    s.ok = false;
    s.reason = bad;
    return;
  }
  if (!in.slots_checked) {
    s.ok = false;
    s.reason = "checking for other packs";
    return;
  }
  if (s.holding && now - s.bad_at < RECOVERY_HOLD_MS) {
    s.ok = false;
    s.reason = "settling after bad data";
    return;
  }
  s.holding = false;
  s.ok = true;
  s.reason = "ok";
}

// data_ok: the fast block and the cell block are fresh. allow_*: user switches.
inline Limits compute_limits(const PackData &d, const LimitConfig &c, LimitState &st, bool data_ok,
                             bool allow_charge, bool allow_discharge) {
  Limits L;
  L.charge_voltage_v = PACK_CELLS * std::min(c.charge_voltage_per_cell, HARD_MAX_CHARGE_V_PER_CELL);
  L.discharge_voltage_v = PACK_CELLS * std::max(c.discharge_voltage_per_cell, HARD_MIN_DISCHARGE_V_PER_CELL);
  if (!data_ok || !d.have_fast || !d.have_cells) {
    L.protection[1] |= 0x08;
    L.warning[1] |= 0x08;
    return L;
  }

  const float tmax = d.temp_max_dC / 10.0f;
  const float tmin = d.temp_min_dC / 10.0f;
  // Worst case of the pack's own max/min and the individual cells.
  uint16_t vmax = d.cell_max_mV, vmin = d.cell_min_mV;
  for (const uint16_t mv : d.cell_mV) {
    vmax = std::max(vmax, mv);
    vmin = std::min(vmin, mv);
  }

  // ---- charge
  float ich = std::min(c.max_charge_current_a, HARD_MAX_CURRENT_A);
  L.charge_reason = "ok";
  if (c.use_pack_limits && d.have_pack_limits) {
    ich = std::min(ich, d.charge_limit_cA / 100.0f);
    if (d.limit_cA > 0)
      ich = std::min(ich, d.limit_cA / 100.0f);
    if (d.charge_limit_cA == 0)
      L.charge_reason = "pack limit 0";
  } else if (c.use_pack_limits && d.limit_cA > 0) {
    ich = std::min(ich, d.limit_cA / 100.0f);
  }
  if (vmax >= std::min(c.charge_stop_mv, HARD_CHARGE_STOP_MV))
    st.charge_latched = true;
  else if (st.charge_latched && vmax < c.charge_resume_mv)
    st.charge_latched = false;
  if (st.charge_latched) {
    ich = 0;
    L.charge_reason = "cell full";
    L.warning[0] |= 0x02;
  } else if (vmax > c.charge_taper_start_mv) {
    const float f = static_cast<float>(c.charge_stop_mv - vmax) / static_cast<float>(c.charge_stop_mv - c.charge_taper_start_mv);
    ich *= clampf(f, 0.0f, 1.0f);
    L.charge_reason = "taper (high cell)";
  }
  if (tmin < c.charge_min_temp_c) {
    ich = 0;
    L.charge_reason = "too cold to charge";
    L.warning[0] |= 0x10;
  } else if (tmax > c.charge_max_temp_c) {
    ich = 0;
    L.charge_reason = "too hot to charge";
    L.warning[0] |= 0x08;
  } else if (tmin < c.charge_full_temp_c) {
    const float f = 0.25f + 0.75f * (tmin - c.charge_min_temp_c) / (c.charge_full_temp_c - c.charge_min_temp_c);
    ich *= clampf(f, 0.25f, 1.0f);
    if (ich > 0)
      L.charge_reason = "cold derate";
  }
  if (!(d.status & STATUS_CHARGE_READY)) {
    ich = 0;
    L.charge_reason = "pack not ready (charge)";
  }
  if (d.alarms & ALARM_FULL) {
    ich = 0;
    L.charge_reason = "pack alarm: full";
    L.protection[0] |= 0x02;
  }
  if (d.alarms & ALARM_TEMPERATURE) {
    ich = 0;
    L.charge_reason = "pack alarm: temperature";
    L.protection[0] |= 0x08;
  }
  if (d.alarms & ~ALARM_KNOWN) {
    ich = 0;
    L.charge_reason = "unknown pack alarm";
    L.protection[1] |= 0x08;
  }
  if (!allow_charge) {
    ich = 0;
    L.charge_reason = "disabled by switch";
  }

  // ---- discharge
  float idis = std::min(c.max_discharge_current_a, HARD_MAX_CURRENT_A);
  L.discharge_reason = "ok";
  if (c.use_pack_limits && d.have_pack_limits) {
    idis = std::min(idis, d.discharge_limit_cA / 100.0f);
    if (d.limit_cA > 0)
      idis = std::min(idis, d.limit_cA / 100.0f);
    if (d.discharge_limit_cA == 0)
      L.discharge_reason = "pack limit 0";
  } else if (c.use_pack_limits && d.limit_cA > 0) {
    idis = std::min(idis, d.limit_cA / 100.0f);
  }
  if (vmin <= std::max(c.discharge_stop_mv, HARD_DISCHARGE_STOP_MV))
    st.discharge_latched = true;
  else if (st.discharge_latched && vmin > c.discharge_resume_mv)
    st.discharge_latched = false;
  if (st.discharge_latched) {
    idis = 0;
    L.discharge_reason = "cell empty";
    L.warning[0] |= 0x04;
    L.force_charge = c.force_charge_on_empty && allow_charge && ich > 0;
  } else if (vmin < c.discharge_taper_start_mv) {
    const float f = static_cast<float>(vmin - c.discharge_stop_mv) / static_cast<float>(c.discharge_taper_start_mv - c.discharge_stop_mv);
    idis *= clampf(f, 0.0f, 1.0f);
    L.discharge_reason = "taper (low cell)";
  }
  if (tmin < c.discharge_min_temp_c) {
    idis = 0;
    L.discharge_reason = "too cold to discharge";
    L.warning[0] |= 0x10;
  } else if (tmax > c.discharge_max_temp_c) {
    idis = 0;
    L.discharge_reason = "too hot to discharge";
    L.warning[0] |= 0x08;
  }
  if (!(d.status & STATUS_DISCHARGE_READY)) {
    idis = 0;
    L.discharge_reason = "pack not ready (discharge)";
  }
  if (d.alarms & ALARM_EMPTY) {
    idis = 0;
    L.discharge_reason = "pack alarm: empty";
    L.protection[0] |= 0x04;
  }
  if (d.alarms & ALARM_DISCHARGE_OVERCURRENT) {
    idis = 0;
    L.discharge_reason = "pack alarm: over-current";
    L.protection[0] |= 0x80;
  }
  if (d.alarms & ALARM_TEMPERATURE) {
    idis = 0;
    L.discharge_reason = "pack alarm: temperature";
  }
  if (d.alarms & ~ALARM_KNOWN) {
    idis = 0;
    L.discharge_reason = "unknown pack alarm";
  }
  if (!allow_discharge) {
    idis = 0;
    L.discharge_reason = "disabled by switch";
  }

  L.charge_current_a = std::max(0.0f, std::floor(ich * 10.0f) / 10.0f);
  L.discharge_current_a = std::max(0.0f, std::floor(idis * 10.0f) / 10.0f);
  L.charge_enable = L.charge_current_a > 0;
  L.discharge_enable = L.discharge_current_a > 0;
  if (!L.charge_enable)
    L.force_charge = false;
  return L;
}

// ---------------------------------------------------------------- Pylon LV CAN

struct CanFrameOut {
  uint32_t id;
  uint8_t len;
  uint8_t data[8];
};

inline void le16(uint8_t *p, int32_t v) {
  const uint16_t u = static_cast<uint16_t>(static_cast<int16_t>(clampf(static_cast<float>(v), -32768.0f, 32767.0f)));
  p[0] = u & 0xFF;
  p[1] = u >> 8;
}
inline void le16u(uint8_t *p, uint32_t v) {
  const uint16_t u = static_cast<uint16_t>(std::min<uint32_t>(v, 0xFFFF));
  p[0] = u & 0xFF;
  p[1] = u >> 8;
}

enum class SocSource { INVERTER, BMS };

inline uint8_t pack_soc(const PackData &d, SocSource s) {
  if (s == SocSource::BMS && d.have_summary)
    return std::min<uint8_t>(d.bms_soc, 100);
  return static_cast<uint8_t>(std::min<uint16_t>(d.soc, 100));
}

inline uint8_t pack_soh(const PackData &d) {
  if (!d.have_summary || d.design_cAh == 0)
    return 100;
  const uint32_t soh = (d.full_cAh * 100u + d.design_cAh / 2) / d.design_cAh;
  return static_cast<uint8_t>(std::min<uint32_t>(soh, 100));
}

// Builds the six Pylon LV frames (0x351, 0x355, 0x356, 0x359, 0x35C, 0x35E).
// Returns the number written to out (6).
inline size_t build_pylon_frames(const PackData &d, const Limits &L, SocSource soc_src, bool send_discharge_voltage,
                                 CanFrameOut out[6]) {
  std::memset(out, 0, sizeof(CanFrameOut) * 6);
  // 0x351: charge voltage (0.1 V), charge current (0.1 A), discharge current (0.1 A)[, discharge voltage (0.1 V)]
  out[0].id = 0x351;
  out[0].len = send_discharge_voltage ? 8 : 6;
  le16u(out[0].data + 0, static_cast<uint32_t>(std::lround(L.charge_voltage_v * 10)));
  le16(out[0].data + 2, static_cast<int32_t>(std::lround(L.charge_current_a * 10)));
  le16(out[0].data + 4, static_cast<int32_t>(std::lround(L.discharge_current_a * 10)));
  if (send_discharge_voltage)
    le16u(out[0].data + 6, static_cast<uint32_t>(std::lround(L.discharge_voltage_v * 10)));
  // 0x355: SOC %, SOH %
  out[1].id = 0x355;
  out[1].len = 4;
  le16u(out[1].data + 0, pack_soc(d, soc_src));
  le16u(out[1].data + 2, pack_soh(d));
  // 0x356: voltage (0.01 V), current (0.1 A, + = charging), temperature (0.1 C)
  out[2].id = 0x356;
  out[2].len = 6;
  le16(out[2].data + 0, d.voltage_cV);
  le16(out[2].data + 2, static_cast<int32_t>(std::lround(d.current_cA / 10.0)));
  le16(out[2].data + 4, d.have_cells ? d.temp_max_dC : d.temperature_C * 10);
  // 0x359: protection, warnings, module count, "PN"
  out[3].id = 0x359;
  out[3].len = 7;
  out[3].data[0] = L.protection[0];
  out[3].data[1] = L.protection[1];
  out[3].data[2] = L.warning[0];
  out[3].data[3] = L.warning[1];
  out[3].data[4] = 0x01;
  out[3].data[5] = 'P';
  out[3].data[6] = 'N';
  // 0x35C: request flags. bit 7 charge enable, bit 6 discharge enable, bit 5 charge immediately
  out[4].id = 0x35C;
  out[4].len = 2;
  out[4].data[0] = (L.charge_enable ? 0x80 : 0) | (L.discharge_enable ? 0x40 : 0) | (L.force_charge ? 0x20 : 0);
  // 0x35E: manufacturer
  out[5].id = 0x35E;
  out[5].len = 8;
  std::memcpy(out[5].data, "PYLON   ", 8);
  return 6;
}

}  // namespace proto
}  // namespace givenergy_bms
}  // namespace esphome
