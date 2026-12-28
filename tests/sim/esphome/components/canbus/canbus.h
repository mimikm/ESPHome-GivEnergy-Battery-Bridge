#pragma once
#include "esphome/core/component.h"
namespace esphome { namespace canbus {
enum Error : uint8_t { ERROR_OK = 0, ERROR_ALLTXBUSY = 2 };
struct CanFrame { bool use_extended_id; bool remote_transmission_request; uint32_t can_id; };
class Canbus {
 public:
  Error send_data(uint32_t id, bool, bool, const uint8_t *data, size_t len);
  void add_frame_callback(std::function<void(const CanFrame &)> f) { cb = std::move(f); }
  std::function<void(const CanFrame &)> cb;
};
}}  // namespace esphome::canbus
