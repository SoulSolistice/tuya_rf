#pragma once
// Host stand-in, see hal.h.

namespace esphome {

class Application {
 public:
  void feed_wdt();
};
extern Application App;

}  // namespace esphome
