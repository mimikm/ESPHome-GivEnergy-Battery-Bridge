// Minimal stand-ins for the ESPHome classes the component uses, so its real
// code can run on a PC against a simulated pack and inverter.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#define ESPHOME_LOG_LEVEL_DEBUG 5
#define ESPHOME_LOG_LEVEL_VERY_VERBOSE 7
#define ESPHOME_LOG_LEVEL 3
namespace esphome {
extern uint32_t sim_now;
inline uint32_t millis() { return sim_now; }
namespace setup_priority { static constexpr float DATA = 600; }
class PollingComponent {
 public:
  virtual ~PollingComponent() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void update() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0; }
};
class GPIOPin {
 public:
  void setup() {}
  void digital_write(bool) {}
};
}  // namespace esphome
