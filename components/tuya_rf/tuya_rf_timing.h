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

/// The time in us from a tick count and the timer behind it, with interrupts off. A tick
/// that is due but not counted yet, `pending()`, is added. LibreTiny's micros() misses it
/// when it was not called since the tick before: an edge then seems to come 2 ms early.
template<typename Ticks, typename Pending, typename Phase>
inline uint32_t tick_clock(uint32_t tick_us, Ticks ticks, Pending pending, Phase phase_us) {
  const uint32_t counted = ticks() * tick_us;
  bool due = pending();
  uint32_t phase = phase_us();
  if (!due && pending()) {
    // The tick came while the timer was read.
    due = true;
    phase = phase_us();
  }
  return counted + phase + (due ? tick_us : 0);
}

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
