#pragma once
// Host stand-in, see hal.h.

namespace esphome {

namespace setup_priority {
static constexpr float DATA = 600.0f;
}

class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0; }
  void mark_failed() { this->failed_ = true; }
  bool is_failed() const { return this->failed_; }
  void status_set_warning() { this->warning_ = true; }
  void status_clear_warning() { this->warning_ = false; }
  bool status_has_warning() const { return this->warning_; }

 protected:
  bool failed_{false};
  bool warning_{false};
};

}  // namespace esphome
