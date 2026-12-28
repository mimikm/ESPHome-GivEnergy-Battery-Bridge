// Runs the real component code against a simulated pack and inverter.
// g++ -std=c++17 -DUSE_GIVENERGY_BMS_CAN -Isim -I../components/givenergy_bms test_component.cpp ../components/givenergy_bms/givenergy_bms.cpp -o test_component
#include "givenergy_bms.h"

#include <map>

using namespace esphome;
using namespace esphome::givenergy_bms;
namespace P = esphome::givenergy_bms::proto;

uint32_t esphome::sim_now = 0;
bool sim_verbose = false;
std::vector<uint8_t> esphome::uart::sim_rx;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("  FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

struct Pack {
  bool on = true, long_read = true, answers_slots = true, second = false, freeze = false, noise = false;
  uint16_t cell[16];
  int16_t current_cA = 0;
  uint16_t clock = 0;
  int writes = 0;
  Pack() { for (auto &c : cell) c = 3320; }
} pack;

static std::vector<uint8_t> pending;
static uint32_t pending_at = 0;

static void put(std::vector<uint8_t> &v, uint32_t x, int n) { for (int i = n - 1; i >= 0; i--) v.push_back(x >> (8 * i)); }

void esphome::uart::sim_tx(const uint8_t *q, size_t len) {
  CHECK(len == 8 && P::crc_ok(q, len));
  if (q[1] != 3 && q[1] != 4) { pack.writes++; return; }
  const uint8_t slave = q[0], fc = q[1];
  const uint16_t start = P::be16(q + 2), count = P::be16(q + 4);
  std::vector<uint8_t> r{slave, fc};
  if (!pack.on) return;
  if (slave != 1) {
    if (pack.noise) { pending.assign(20, 0x5A); pending_at = sim_now + 80; return; }
    if (!pack.answers_slots && !(pack.second && slave == 3)) return;
    put(r, start, 2);
    const bool full = pack.second && slave == 3;
    for (int i = 0; i < 10; i++) put(r, full ? 0x4141 : 0, 2);
    put(r, 0, 2);
    for (int i = 0; i < 5; i++) put(r, full ? 200 : 0xF556, 2);
    put(r, full ? 1 : 0, 2);
    for (int i = 17; i < 21; i++) put(r, 0, 2);
  } else if (fc == 3) {
    if (count == 11 && !pack.long_read) return;
    uint32_t sum = 0;
    for (auto c : pack.cell) sum += c;
    r.push_back(count * 2);
    const uint16_t regs[11] = {pack.clock, 11490, 0xCF, 0, 60, uint16_t(sum / 10), uint16_t(pack.current_cA), 20, 7000, 5100, 5100};
    for (int i = 0; i < count; i++) put(r, regs[i], 2);
  } else if (start == 40) {
    put(r, start, 2);
    uint16_t mx = 0, mn = 65535;
    for (auto c : pack.cell) { put(r, c, 2); mx = std::max(mx, c); mn = std::min(mn, c); }
    put(r, 210, 2); put(r, 180, 2); put(r, mx, 2); put(r, mn, 2);
  } else {
    put(r, start, 2);
    std::vector<uint8_t> b(count * 2, 0);
    if (start == 21) b[0] = 16;
    if (start == 0) { std::memcpy(b.data(), "TEST000001", 10); b[33] = 1; }
    r.insert(r.end(), b.begin(), b.end());
  }
  const uint16_t c = P::crc16(r.data(), r.size());
  r.push_back(c & 0xFF); r.push_back(c >> 8);
  pending = r;
  pending_at = sim_now + 80;
}

static bool inverter_acks = true;
static int queued = 0;
static std::map<uint32_t, std::vector<uint8_t>> last_can;
static uint32_t last_can_at = 0;
canbus::Error canbus::Canbus::send_data(uint32_t id, bool, bool, const uint8_t *d, size_t n) {
  last_can[id] = std::vector<uint8_t>(d, d + n);
  last_can_at = sim_now;
  if (inverter_acks) { queued = 0; return ERROR_OK; }
  return ++queued > 6 ? ERROR_ALLTXBUSY : ERROR_OK;
}

struct Dut : GivEnergyBms {
  using GivEnergyBms::fast_count_; using GivEnergyBms::link_ok_; using GivEnergyBms::limit_exceeded_;
  using GivEnergyBms::can_active_; using GivEnergyBms::safety_; using GivEnergyBms::slots_checked_;
};
static canbus::Canbus can;

static void run(Dut &d, uint32_t ms) {
  for (uint32_t i = 0; i < ms; i += 5) {
    sim_now += 5;
    if (!pack.freeze && sim_now % 1000 < 5) pack.clock++;
    if (!pending.empty() && int32_t(sim_now - pending_at) >= 0) { uart::sim_rx = pending; pending.clear(); }
    d.loop();
  }
}
static int can_charge() { auto &f = last_can[0x351]; return f.size() < 6 ? -1 : f[2] | f[3] << 8; }
static int can_discharge() { auto &f = last_can[0x351]; return f.size() < 6 ? -1 : f[4] | f[5] << 8; }
static void fresh(Dut &d, uint32_t t0 = 5000) {
  pack = Pack(); pending.clear(); uart::sim_rx.clear(); last_can.clear(); inverter_acks = true; queued = 0;
  sim_now = t0;
  d.set_canbus(&can);
  d.setup();
}
static bool why(Dut &d, const char *s) { return std::strcmp(d.safety_.reason, s) == 0; }

int main(int argc, char **) {
  sim_verbose = argc > 1;
  { std::printf("switches start off, then enable\n"); Dut d; fresh(d); run(d, 15000);
    CHECK(d.safety_.ok && d.can_active_ && d.link_ok_ && can_charge() == 0 && can_discharge() == 0);
    CHECK(last_can[0x35C][0] == 0);
    d.set_allow_charge(true); d.set_allow_discharge(true); run(d, 2000);
    CHECK(can_charge() == 250 && can_discharge() == 250); CHECK(d.fast_count_ == 11);
    run(d, 600000); CHECK(d.safety_.ok && can_charge() == 250); CHECK(pack.writes == 0);

    std::printf("pack lost: 0 A, then silence, then recovery\n");
    pack.on = false; run(d, 5000); CHECK(can_charge() == 0 && can_discharge() == 0 && d.can_active_);
    CHECK(P::be16(last_can[0x356].data()) != 0);
    run(d, 15000); CHECK(!d.can_active_ && sim_now - last_can_at > 1500 && !d.link_ok_);
    pack.on = true; run(d, 10000); CHECK(d.safety_.ok && can_charge() == 250);

    std::printf("one impossible cell reading\n");
    pack.cell[4] = 60; run(d, 4000); CHECK(can_charge() == 0 && !d.safety_.ok && why(d, "cell voltage out of range"));
    pack.cell[4] = 3320; run(d, 5000); CHECK(can_charge() == 0); run(d, 9000); CHECK(can_charge() == 250);
    pack.cell[4] = 60; run(d, 20000); CHECK(!d.can_active_); pack.cell[4] = 3320; run(d, 15000); CHECK(can_charge() == 250);

    std::printf("frozen pack data\n");
    pack.freeze = true; run(d, 25000); CHECK(d.safety_.ok); run(d, 10000); CHECK(!d.safety_.ok && can_charge() == 0);
    pack.freeze = false; run(d, 15000); CHECK(d.safety_.ok);

    std::printf("second pack appears while running, then goes\n");
    pack.second = true; run(d, 65000); CHECK(why(d, "more than one pack found") && !d.can_active_);
    pack.second = false; run(d, 80000); CHECK(d.safety_.ok);

    std::printf("inverter not acknowledging\n");
    inverter_acks = false; queued = 0; run(d, 4000); CHECK(!d.link_ok_ && d.can_active_);
    inverter_acks = true; run(d, 8000); CHECK(d.link_ok_);

    std::printf("inverter ignores the limits\n");
    d.set_allow_discharge(false); pack.current_cA = -1300; run(d, 20000); CHECK(!d.limit_exceeded_);
    run(d, 15000); CHECK(d.limit_exceeded_); pack.current_cA = -30; run(d, 2000); CHECK(!d.limit_exceeded_); }
  { std::printf("second pack present from the start: never sends\n"); Dut d; fresh(d); pack.second = true;
    d.set_allow_charge(true); run(d, 60000); CHECK(!d.can_active_ && last_can.empty() && why(d, "more than one pack found")); }
  { std::printf("pack that leaves empty slots unanswered\n"); Dut d; fresh(d); pack.answers_slots = false;
    d.set_allow_charge(true); run(d, 30000); CHECK(d.safety_.ok && can_charge() == 250); }
  { std::printf("garbled replies from another slot count as a pack\n"); Dut d; fresh(d); pack.noise = true;
    run(d, 30000); CHECK(!d.safety_.ok && !d.can_active_); }
  { std::printf("pack without HR26/HR27\n"); Dut d; fresh(d); pack.long_read = false;
    d.set_allow_charge(true); run(d, 60000); CHECK(d.fast_count_ == 9 && d.safety_.ok && can_charge() == 250); }
  { std::printf("millisecond counter roll-over after 49.7 days\n"); Dut d; fresh(d, 0xFFFFFFFFu - 60000);
    d.set_allow_charge(true); run(d, 40000); CHECK(d.safety_.ok); run(d, 60000); CHECK(d.safety_.ok && can_charge() == 250 && d.link_ok_); }
  std::printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL TESTS PASSED", failures);
  return failures ? 1 : 0;
}
