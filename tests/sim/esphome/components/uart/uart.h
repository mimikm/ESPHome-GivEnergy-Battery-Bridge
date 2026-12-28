#pragma once
#include "esphome/core/component.h"
namespace esphome { namespace uart {
extern std::vector<uint8_t> sim_rx;
void sim_tx(const uint8_t *data, size_t len);
class UARTDevice {
 public:
  size_t available() { return sim_rx.size(); }
  bool read_byte(uint8_t *b) {
    if (sim_rx.empty()) return false;
    *b = sim_rx.front();
    sim_rx.erase(sim_rx.begin());
    return true;
  }
  void write_array(const uint8_t *d, size_t n) { sim_tx(d, n); }
  void flush() {}
};
}}  // namespace esphome::uart
