#pragma once
// Host stand-in, see hal.h. A received code ends up in `received`.

#include "esphome/core/hal.h"

#include <cstdint>
#include <functional>
#include <vector>

namespace esphome {
namespace remote_base {

using RawTimings = std::vector<int32_t>;
enum ToleranceMode : uint8_t { TOLERANCE_MODE_PERCENTAGE = 0, TOLERANCE_MODE_TIME = 1 };

class RemoteComponentBase {
 public:
  explicit RemoteComponentBase(InternalGPIOPin *pin) : pin_(pin) {}

 protected:
  InternalGPIOPin *pin_;
};

class RemoteTransmitData {
 public:
  const RawTimings &get_data() const { return this->data_; }
  void set_data(const RawTimings &data) { this->data_ = data; }

 protected:
  RawTimings data_;
};

class RemoteTransmitterBase : public RemoteComponentBase {
 public:
  explicit RemoteTransmitterBase(InternalGPIOPin *pin) : RemoteComponentBase(pin) {}
  void transmit(const RawTimings &code, uint32_t send_times, uint32_t send_wait) {
    this->temp_.set_data(code);
    this->send_internal(send_times, send_wait);
  }

 protected:
  virtual void send_internal(uint32_t send_times, uint32_t send_wait) = 0;
  RemoteTransmitData temp_;
};

class RemoteReceiverBase : public RemoteComponentBase {
 public:
  explicit RemoteReceiverBase(InternalGPIOPin *pin) : RemoteComponentBase(pin) {}
  std::vector<RawTimings> received;
  std::function<void()> on_code;  // what an automation would do

 protected:
  void call_listeners_dumpers_() {
    this->received.push_back(this->temp_);
    if (this->on_code)
      this->on_code();
  }
  RawTimings temp_;
  uint32_t tolerance_{25};
  ToleranceMode tolerance_mode_{TOLERANCE_MODE_PERCENTAGE};
};

}  // namespace remote_base
}  // namespace esphome
