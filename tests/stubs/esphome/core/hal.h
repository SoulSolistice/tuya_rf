#pragma once
// Host stand-ins for the parts of ESPHome that tuya_rf uses, for tests that run the
// component itself (tests/test_component.cpp, which provides the functions declared
// here). Only what the component needs, with ESPHome's names and signatures.

#include <cstdint>

#define IRAM_ATTR
#define HOT

namespace esphome {

namespace gpio {
enum Flags : uint8_t { FLAG_INPUT = 1, FLAG_OUTPUT = 2, FLAG_PULLDOWN = 8 };
inline Flags operator|(Flags a, Flags b) { return static_cast<Flags>(static_cast<int>(a) | static_cast<int>(b)); }
enum InterruptType : uint8_t { INTERRUPT_ANY_EDGE = 3 };
}  // namespace gpio

uint32_t millis();
uint32_t micros();
void delayMicroseconds(uint32_t us);

class ISRInternalGPIOPin {
 public:
  ISRInternalGPIOPin() = default;
  explicit ISRInternalGPIOPin(uint8_t pin) : pin_(pin) {}
  bool digital_read();

 protected:
  uint8_t pin_{0};
};

class InternalGPIOPin {
 public:
  explicit InternalGPIOPin(uint8_t pin) : pin_(pin) {}
  void setup() {}
  void pin_mode(gpio::Flags flags);
  bool digital_read();
  void digital_write(bool value);
  uint8_t get_pin() const { return this->pin_; }
  bool is_inverted() const { return false; }
  ISRInternalGPIOPin to_isr() const { return ISRInternalGPIOPin(this->pin_); }
  template<typename T> void attach_interrupt(void (*func)(T *), T *arg, gpio::InterruptType) const {
    this->attach_(reinterpret_cast<void (*)(void *)>(func), arg);
  }
  void detach_interrupt() const { this->attach_(nullptr, nullptr); }

 protected:
  void attach_(void (*func)(void *), void *arg) const;
  uint8_t pin_;
};

}  // namespace esphome
