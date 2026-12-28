// Host tests for givenergy_proto.h
// g++ -std=c++17 -O2 -Wall -Wextra -I../components/givenergy_bms test_proto.cpp -o test_proto && ./test_proto caps...
#include "givenergy_proto.h"

#include <cassert>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace esphome::givenergy_bms::proto;

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static std::vector<uint8_t> hex(const std::string &s) {
  std::vector<uint8_t> v;
  for (size_t i = 0; i + 1 < s.size(); i += 2)
    v.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
  return v;
}

static std::vector<uint8_t> with_crc(std::vector<uint8_t> v) {
  const uint16_t c = crc16(v.data(), v.size());
  v.push_back(c & 0xFF);
  v.push_back(c >> 8);
  return v;
}

// ------------------------------------------------------------------ captures

struct Stats {
  int fast = 0, info = 0, summary = 0, cells = 0, other = 0, unanswered = 0;
};

static void replay(const char *path, PackData &d, Stats &st, std::vector<std::pair<double, PackData>> &snaps) {
  std::ifstream f(path);
  std::string line;
  std::vector<uint8_t> bytes;
  std::vector<double> times;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    std::istringstream ss(line);
    double t;
    std::string h;
    ss >> t >> h;
    for (uint8_t b : hex(h)) {
      bytes.push_back(b);
      times.push_back(t);
    }
  }
  size_t i = 0;
  while (i + 8 <= bytes.size()) {
    const uint8_t *p = bytes.data() + i;
    if ((p[1] == 3 || p[1] == 4) && crc_ok(p, 8)) {
      Request r{p[0], p[1], be16(p + 2), be16(p + 4)};
      const size_t after = i + 8;
      const size_t window = std::min<size_t>(bytes.size() - after, 6 + 2 * r.count + 4);
      ParseResult res = parse_response(r, bytes.data() + after, window);
      if (res.status == ParseStatus::OK && res.frame_offset == 0) {
        if (r.function == 3) {
          decode_holding(d, r.start, res.data, res.data_len);
          st.fast++;
        } else if (r.slave == 1) {
          decode_input(d, r.start, res.data, res.data_len);
          if (r.start == 0) st.info++;
          else if (r.start == 21) st.summary++;
          else if (r.start == 40) st.cells++;
        } else {
          st.other++;
        }
        snaps.push_back({times[after], d});
        i = after + res.frame_len;
        continue;
      }
      st.unanswered++;
      i = after;
      continue;
    }
    i++;
  }
}

static void print_pack(const PackData &d) {
  std::printf("  serial=%s fw=%u cycles=%u cells=%u design=%.2fAh full=%.2fAh remain=%.2fAh bms_soc=%u%%\n", d.serial,
              d.firmware, d.cycles, d.cell_count, d.design_cAh / 100.0, d.full_cAh / 100.0, d.remaining_cAh / 100.0,
              d.bms_soc);
  std::printf("  status=0x%04X alarms=0x%04X soc=%u%% V=%.2f I=%.2f T=%d limit=%.2fA pack_limits=%d\n", d.status, d.alarms,
              d.soc, d.voltage_cV / 100.0, d.current_cA / 100.0, d.temperature_C, d.limit_cA / 100.0, d.have_pack_limits);
  std::printf("  cells:");
  for (int i = 0; i < 16; i++) std::printf(" %u", d.cell_mV[i]);
  std::printf("  max=%u min=%u  temps max=%.1f min=%.1f sensors=%.1f/%.1f/%.1f/%.1f/%.1f\n", d.cell_max_mV, d.cell_min_mV,
              d.temp_max_dC / 10.0, d.temp_min_dC / 10.0, d.sensor_temp_dC[0] / 10.0, d.sensor_temp_dC[1] / 10.0,
              d.sensor_temp_dC[2] / 10.0, d.sensor_temp_dC[3] / 10.0, d.sensor_temp_dC[4] / 10.0);
}

static void print_frames(const PackData &d, const Limits &L) {
  CanFrameOut fr[6];
  build_pylon_frames(d, L, SocSource::INVERTER, false, fr);
  for (auto &f : fr) {
    std::printf("    0x%03X [%u]", f.id, f.len);
    for (int k = 0; k < f.len; k++) std::printf(" %02X", f.data[k]);
    std::printf("\n");
  }
}

// ------------------------------------------------------------------ unit tests

static void test_parser() {
  std::printf("parser tests\n");
  // FC3 reply from capture 1 (fast block)
  auto rep = hex("01031215592ce200cf0000005d14b5ffc700151b589ce4");
  Request fast{1, 3, 17, 9};
  auto r = parse_response(fast, rep.data(), rep.size());
  CHECK(r.status == ParseStatus::OK && r.data_len == 18 && r.frame_offset == 0);
  PackData d;
  decode_holding(d, 17, r.data, r.data_len);
  CHECK(d.soc == 93 && d.voltage_cV == 5301 && d.current_cA == -57 && d.status == 0xCF && d.limit_cA == 7000);
  CHECK(!d.have_pack_limits);

  // Incomplete -> INCOMPLETE, then complete
  r = parse_response(fast, rep.data(), 10);
  CHECK(r.status == ParseStatus::INCOMPLETE);

  // Our own request echoed back first, then junk, then the reply
  uint8_t req[8];
  build_read_request(fast, req);
  std::vector<uint8_t> echo(req, req + 8);
  echo.push_back(0x49);
  echo.push_back(0xFE);
  echo.insert(echo.end(), rep.begin(), rep.end());
  r = parse_response(fast, echo.data(), echo.size());
  CHECK(r.status == ParseStatus::OK && r.frame_offset == 10);

  // FC4 echo-address reply (capture 2, block 21..39)
  auto b2 = hex("010400151003240000d127cffafffffd6300002426000027d8000020ae5a00000e1800000000000bce00fab3");
  Request rq2{1, 4, 21, 19};
  r = parse_response(rq2, b2.data(), b2.size());
  CHECK(r.status == ParseStatus::OK && r.data_len == 38);
  CHECK(decode_input(d, 21, r.data, r.data_len));
  CHECK(d.cell_count == 16 && d.cycles == 804 && d.pack_mV == 53543 && d.cell_sum_mV == 53242 && d.current_mA == -669);
  CHECK(d.full_cAh == 9254 && d.design_cAh == 10200 && d.remaining_cAh == 8366 && d.bms_soc == 90);
  CHECK(d.word28 == 0x0E18 && d.firmware == 3022);

  // FC4 with the echo of our request in front: echo looks like a header with the right start address
  uint8_t req2[8];
  build_read_request(rq2, req2);
  std::vector<uint8_t> e2(req2, req2 + 8);
  e2.insert(e2.end(), b2.begin(), b2.end());
  r = parse_response(rq2, e2.data(), e2.size());
  CHECK(r.status == ParseStatus::OK && r.frame_offset == 8);
  // ...and while only part of the reply has arrived, it must wait
  r = parse_response(rq2, e2.data(), 8 + 20);
  CHECK(r.status == ParseStatus::INCOMPLETE);

  // Exception reply
  auto ex = with_crc({0x01, 0x83, 0x02});
  r = parse_response(Request{1, 3, 17, 11}, ex.data(), ex.size());
  CHECK(r.status == ParseStatus::EXCEPTION && r.exception_code == 2);

  // Wrong slave is ignored
  auto other = hex("0204000000000000000000000000000000000000000000000000f556f556f556f556f55600000000000000000000a9bb");
  r = parse_response(Request{1, 4, 0, 21}, other.data(), other.size());
  CHECK(r.status == ParseStatus::INCOMPLETE);

  // Block 1 and block 3 from capture 3
  // (serial number replaced by a made-up one)
  auto b1 = with_crc(hex("010400005445535430303030303120202020202020202020000000bb00ad00af00d700d100010000000000000000"));
  r = parse_response(Request{1, 4, 0, 21}, b1.data(), b1.size());
  CHECK(r.status == ParseStatus::OK);
  decode_input(d, 0, r.data, r.data_len);
  CHECK(std::string(d.serial) == "TEST000001" && d.sensor_temp_dC[0] == 187 && d.sensor_temp_dC[4] == 209 && d.present == 1);
  auto b3 = hex("010400280cf20cf40cf40cf40cf40cf40cf40cf40cf40cf40cf40cf40cf40cf50cf50cf700d700ad0cf70cf26739");
  r = parse_response(Request{1, 4, 40, 20}, b3.data(), b3.size());
  CHECK(r.status == ParseStatus::OK);
  decode_input(d, 40, r.data, r.data_len);
  CHECK(d.cell_mV[0] == 3314 && d.cell_mV[15] == 3319 && d.temp_max_dC == 215 && d.temp_min_dC == 173 &&
        d.cell_max_mV == 3319 && d.cell_min_mV == 3314);

  // Request builder matches what the GivEnergy inverter sends
  build_read_request(fast, req);
  CHECK(std::vector<uint8_t>(req, req + 8) == hex("010300110009d5c9"));
  build_read_request(Request{3, 4, 40, 20}, req);
  CHECK(std::vector<uint8_t>(req, req + 8) == hex("03040028001471ef"));
}

static PackData healthy() {
  PackData d;
  d.have_fast = d.have_cells = d.have_summary = true;
  d.status = 0xCF;
  d.soc = 60;
  d.voltage_cV = 5300;
  d.cell_count = 16;
  d.limit_cA = 7000;
  for (auto &c : d.cell_mV) c = 3310;
  d.cell_mV[3] = d.cell_max_mV = 3312;
  d.cell_mV[7] = d.cell_min_mV = 3308;
  d.temp_max_dC = 210;
  d.temp_min_dC = 180;
  d.full_cAh = 9254;
  d.design_cAh = 10200;
  return d;
}

static void test_limits() {
  std::printf("limit tests\n");
  LimitConfig c;
  LimitState st;
  PackData d = healthy();
  Limits L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 25.0f && L.discharge_current_a == 25.0f && L.charge_enable && L.discharge_enable);
  CHECK(std::abs(L.charge_voltage_v - 55.2f) < 0.01f && std::abs(L.discharge_voltage_v - 48.0f) < 0.01f);

  // stale data -> everything off
  L = compute_limits(d, c, st, false, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 0 && !L.charge_enable && !L.discharge_enable);

  // HR25 = 20 A caps both
  d.limit_cA = 2000;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 20.0f && L.discharge_current_a == 20.0f);
  d.limit_cA = 7000;

  // HR26/HR27 from the pack
  d.have_pack_limits = true;
  d.charge_limit_cA = 1550;
  d.discharge_limit_cA = 0;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 15.5f && L.discharge_current_a == 0 && !L.discharge_enable);
  d.have_pack_limits = false;

  // taper and full latch with hysteresis
  d.cell_max_mV = 3475;  // halfway 3400..3550
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 12.5f);
  d.cell_max_mV = 3550;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && st.charge_latched && (L.warning[0] & 0x02));
  d.cell_max_mV = 3390;  // below taper start but above resume -> still latched
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && st.charge_latched);
  d.cell_max_mV = 3370;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 25.0f && !st.charge_latched);

  // empty latch, force charge only when enabled
  d.cell_min_mV = 2950;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.discharge_current_a == 0 && st.discharge_latched && !L.force_charge);
  c.force_charge_on_empty = true;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.force_charge);
  c.force_charge_on_empty = false;
  d.cell_min_mV = 3120;  // above taper start, below resume -> still latched
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.discharge_current_a == 0);
  d.cell_min_mV = 3200;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.discharge_current_a == 25.0f);

  // temperatures
  d.temp_min_dC = 10;  // 1.0 C
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 25.0f);
  d.temp_min_dC = 60;  // 6.0 C -> 0.25 + 0.75 * 4/8 = 0.625
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 15.6f);
  d.temp_min_dC = 180;
  d.temp_max_dC = 470;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 25.0f);
  d.temp_max_dC = 210;

  // status bits and alarms
  d.status = 0x8F;  // discharge ready, charge not yet
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 25.0f);
  d.status = 0x0E;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 0);
  d.status = 0xCF;
  d.alarms = ALARM_FULL;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 25.0f && (L.protection[0] & 0x02));
  d.alarms = ALARM_EMPTY;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 25.0f && L.discharge_current_a == 0);
  d.alarms = 0x0010;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 0);
  d.alarms = 0;

  // user switches
  L = compute_limits(d, c, st, true, false, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 25.0f);

  // frames
  L = compute_limits(d, c, st, true, true, true);
  CanFrameOut fr[6];
  build_pylon_frames(d, L, SocSource::INVERTER, false, fr);
  CHECK(fr[0].id == 0x351 && fr[0].len == 6 && fr[0].data[0] == 0x28 && fr[0].data[1] == 0x02);  // 552 dV
  CHECK(fr[0].data[2] == 0xFA && fr[0].data[3] == 0x00);                                          // 250 dA
  CHECK(fr[1].id == 0x355 && fr[1].data[0] == 60 && fr[1].data[2] == 91);                         // SOH 92.54/102
  CHECK(fr[2].id == 0x356 && fr[2].data[0] == (5300 & 0xFF) && fr[2].data[1] == (5300 >> 8));
  CHECK(fr[4].id == 0x35C && fr[4].data[0] == 0xC0);
  CHECK(fr[5].id == 0x35E && std::memcmp(fr[5].data, "PYLON   ", 8) == 0);
  d.current_cA = -1963;  // -19.63 A -> -196 dA
  build_pylon_frames(d, L, SocSource::INVERTER, true, fr);
  const int16_t i_dA = static_cast<int16_t>(fr[2].data[2] | fr[2].data[3] << 8);
  CHECK(i_dA == -196 && fr[0].len == 8);
}

static void test_hard_caps() {
  std::printf("hard cap tests\n");
  LimitConfig c;
  c.max_charge_current_a = c.max_discharge_current_a = 500;
  c.charge_voltage_per_cell = 4.5f;
  c.discharge_voltage_per_cell = 1.0f;
  c.charge_stop_mv = 4400;
  c.discharge_stop_mv = 2000;
  LimitState st;
  PackData d = healthy();
  d.limit_cA = 0;  // pack gives no limit
  Limits L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == HARD_MAX_CURRENT_A && L.discharge_current_a == HARD_MAX_CURRENT_A);
  CHECK(std::abs(L.charge_voltage_v - 56.8f) < 0.01f && std::abs(L.discharge_voltage_v - 44.8f) < 0.01f);
  d.cell_mV[5] = 3600;  // one high cell the pack's own maximum does not show
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a > 0);
  d.cell_mV[5] = 2800;
  L = compute_limits(d, c, st, true, true, true);
  CHECK(L.discharge_current_a == 0);
  // alarm bits nobody has documented stop both directions
  for (uint16_t bit : {0x0002, 0x0100, 0x8000}) {
    LimitState s2;
    d = healthy();
    d.alarms = bit;
    L = compute_limits(d, LimitConfig{}, s2, true, true, true);
    CHECK(L.charge_current_a == 0 && L.discharge_current_a == 0);
  }
}

static bool is(const char *a, const char *b) { return a != nullptr && std::strcmp(a, b) == 0; }

static void test_safety() {
  std::printf("safety tests\n");
  PackData d = healthy();
  CHECK(implausible(d) == nullptr);
  { PackData x = d; x.cell_count = 15; CHECK(is(implausible(x), "cell count is not 16")); }
  { PackData x = d; x.soc = 101; CHECK(implausible(x)); }
  { PackData x = d; x.cell_mV[0] = 0; CHECK(is(implausible(x), "cell voltage out of range")); }
  { PackData x = d; x.cell_mV[15] = 0xFFFF; CHECK(is(implausible(x), "cell voltage out of range")); }
  { PackData x = d; x.cell_max_mV = 3400; CHECK(is(implausible(x), "cell max/min do not match the cells")); }
  { PackData x = d; x.cell_min_mV = 3200; CHECK(is(implausible(x), "cell max/min do not match the cells")); }
  { PackData x = d; x.voltage_cV = 5000; CHECK(is(implausible(x), "cells do not add up to pack voltage")); }
  { PackData x = d; x.voltage_cV = 5345; CHECK(implausible(x) == nullptr); }  // normal offset under load
  { PackData x = d; x.temp_min_dC = -2730; CHECK(is(implausible(x), "temperature out of range")); }  // no sensor
  { PackData x = d; x.temp_max_dC = 100; CHECK(implausible(x)); }                                     // max < min
  { PackData x = d; x.current_cA = 30000; CHECK(is(implausible(x), "current out of range")); }
  { PackData zeros; CHECK(implausible(zeros)); }

  // sequence: start up, scan, run
  SafetyState s;
  SafetyInput in;
  update_safety(s, d, in, 0);
  CHECK(!s.ok && is(s.reason, "no data"));
  in.fresh = true;
  update_safety(s, d, in, 1000);
  CHECK(!s.ok && is(s.reason, "checking for other packs"));
  in.slots_checked = true;
  d.clock++;
  update_safety(s, d, in, 2000);
  CHECK(s.ok);

  // one bad reading blocks at once and needs 10 s of good data afterwards
  PackData bad = d;
  bad.cell_mV[2] = 100;
  update_safety(s, bad, in, 3000);
  CHECK(!s.ok);
  uint32_t t = 4000;
  for (; t < 13000; t += 1000) { d.clock++; update_safety(s, d, in, t); CHECK(!s.ok && is(s.reason, "settling after bad data")); }
  d.clock++;
  update_safety(s, d, in, 13000);
  CHECK(s.ok);

  // the same answer over and over: the clock stands still
  for (t = 14000; t <= 43000; t += 1000) update_safety(s, d, in, t);
  CHECK(s.ok);
  update_safety(s, d, in, 44000);
  CHECK(!s.ok && is(s.reason, "pack data is frozen"));

  // a second pack
  d.clock++;
  in.extra_pack = true;
  update_safety(s, d, in, 60000);
  CHECK(!s.ok && is(s.reason, "more than one pack found"));
  in.extra_pack = false;

  // pack lost and back, across the 32-bit millisecond roll-over
  SafetyState w;
  in.fresh = true;
  update_safety(w, d, in, 0xFFFFFF00u);
  CHECK(w.ok);
  d.clock++;
  update_safety(w, d, in, 0x00000100u);
  CHECK(w.ok);
  in.fresh = false;
  update_safety(w, d, in, 0x00000500u);
  CHECK(!w.ok && is(w.reason, "no data"));
  in.fresh = true;
  update_safety(w, d, in, 0x00100000u);  // long gap: the clock timer starts afresh
  CHECK(w.ok);

  // blocked means 0 A and the comms bits, whatever the switches say
  LimitState st;
  Limits L = compute_limits(d, LimitConfig{}, st, w.ok && false, true, true);
  CHECK(L.charge_current_a == 0 && L.discharge_current_a == 0 && (L.protection[1] & 0x08));

  // slot detection with the reply an empty slot really gives, and a pack
  auto empty = hex("0204000000000000000000000000000000000000000000000000f556f556f556f556f55600000000000000000000a9bb");
  Request rq{2, 4, 0, 21};
  auto r = parse_response(rq, empty.data(), empty.size());
  CHECK(r.status == ParseStatus::OK);
  PackData slot;
  decode_input(slot, 0, r.data, r.data_len);
  CHECK(!slot_occupied(slot));
  auto full = with_crc(hex("020400005445535430303030303120202020202020202020000000bb00ad00af00d700d100010000000000000000"));
  r = parse_response(rq, full.data(), full.size());
  CHECK(r.status == ParseStatus::OK);
  PackData slot2;
  decode_input(slot2, 0, r.data, r.data_len);
  CHECK(slot_occupied(slot2));
}

int main(int argc, char **argv) {
  test_parser();
  test_limits();
  test_hard_caps();
  test_safety();
  for (int a = 1; a < argc; a++) {
    PackData d;
    Stats st;
    std::vector<std::pair<double, PackData>> snaps;
    replay(argv[a], d, st, snaps);
    std::printf("\ncapture %s\n  replies decoded: fast=%d info=%d summary=%d cells=%d empty-slot=%d unanswered=%d\n", argv[a],
                st.fast, st.info, st.summary, st.cells, st.other, st.unanswered);
    print_pack(d);
    // Real readings must never trip the checks.
    int blocked = 0, checked = 0;
    SafetyState safety;
    double prev = -1;
    for (auto &s : snaps) {
      if (!s.second.have_cells || !s.second.have_summary) continue;
      SafetyInput in;
      in.slots_checked = true;
      in.fresh = prev >= 0 && s.first - prev <= 3.0;
      const bool gap = !in.fresh;
      prev = s.first;
      update_safety(safety, s.second, in, static_cast<uint32_t>(s.first * 1000));
      if (gap) continue;
      checked++;
      if (!safety.ok) {
        if (blocked++ == 0) std::printf("  BLOCKED at %.1f s: %s\n", s.first, safety.reason);
      }
    }
    std::printf("  safety: %d readings checked, %d blocked\n", checked, blocked);
    CHECK(blocked == 0);
    // Show the CAN output at a few moments: max charge current, max discharge current, last
    LimitConfig c;
    const PackData *chg = nullptr, *dis = nullptr;
    for (auto &s : snaps) {
      if (!s.second.have_cells) continue;
      if (!chg || s.second.current_cA > chg->current_cA) chg = &s.second;
      if (!dis || s.second.current_cA < dis->current_cA) dis = &s.second;
    }
    for (auto *p : {chg, dis}) {
      if (!p) continue;
      LimitState ls;
      Limits L = compute_limits(*p, c, ls, true, true, true);
      std::printf("  at I=%.2f A, cell max %u min %u, T %.1f..%.1f: charge %.1f A (%s), discharge %.1f A (%s)\n",
                  p->current_cA / 100.0, p->cell_max_mV, p->cell_min_mV, p->temp_min_dC / 10.0, p->temp_max_dC / 10.0,
                  L.charge_current_a, L.charge_reason, L.discharge_current_a, L.discharge_reason);
      print_frames(*p, L);
    }
  }
  std::printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL TESTS PASSED", failures);
  return failures ? 1 : 0;
}
