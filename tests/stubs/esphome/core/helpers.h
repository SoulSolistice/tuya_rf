#pragma once
// Host stand-in, see hal.h.

namespace esphome {

/// Holds pin interrupts back; the test delivers a pending one when the last lock goes.
class InterruptLock {
 public:
  InterruptLock();
  ~InterruptLock();
};

class HighFrequencyLoopRequester {
 public:
  void start() {}
  void stop() {}
};

}  // namespace esphome
