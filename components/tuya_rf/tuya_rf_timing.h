#pragma once
// Timing helpers of tuya_rf, free of ESPHome includes so they can be tested on
// the host (tests/test_timing.cpp).

#include <cstdint>

namespace esphome {
namespace tuya_rf {
namespace timing {

/// Whether `target` (a micros() value) has been reached at `now`. Correct across
/// the wrap of the 32-bit microsecond counter (every 2^32 us, about 71.6 min), as
/// long as the two are less than 2^31 us apart.
inline bool time_reached(uint32_t now, uint32_t target) { return static_cast<int32_t>(target - now) <= 0; }

/// Measures a pause with micros() on LibreTiny's Beken targets, whose clock loses the
/// ticks that come while interrupts are off, and gets them back in one step whenever the
/// SDK corrects its count. Such steps are whole ticks and are left out. So is a whole
/// tick in which nobody asked, as when WiFi was busy that long: the pause gets longer
/// then, never shorter.
class PauseTimer {
 public:
  explicit PauseTimer(int32_t tick_us) : tick_us_(tick_us) {}
  void start(uint32_t now) {
    this->last_ = now;
    this->elapsed_ = 0;
  }
  uint32_t elapsed(uint32_t now) {
    const int32_t step = static_cast<int32_t>(now - this->last_) % this->tick_us_;
    this->elapsed_ += step < 0 ? step + this->tick_us_ : step;
    this->last_ = now;
    return this->elapsed_;
  }

 protected:
  int32_t tick_us_;
  uint32_t last_{0};
  uint32_t elapsed_{0};
};

}  // namespace timing
}  // namespace tuya_rf
}  // namespace esphome
