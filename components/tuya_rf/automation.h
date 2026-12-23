#pragma once

#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "tuya_rf.h"

namespace esphome {
namespace tuya_rf {

template<typename... Ts> class TurnOffReceiverAction : public Action<Ts...> {
 public:
  TurnOffReceiverAction(TuyaRfComponent *tuya_rf) : tuya_rf_(tuya_rf) {}

  void play(const Ts &...x) override { this->tuya_rf_->turn_off_receiver(); }

 protected:
  TuyaRfComponent *tuya_rf_;
};

template<typename... Ts> class TurnOnReceiverAction : public Action<Ts...> {
 public:
  TurnOnReceiverAction(TuyaRfComponent *tuya_rf) : tuya_rf_(tuya_rf) {}

  void play(const Ts &...x) override { this->tuya_rf_->turn_on_receiver(); }

 protected:
  TuyaRfComponent *tuya_rf_;
};

template<typename... Ts> class SetFrequencyAction : public Action<Ts...> {
 public:
  SetFrequencyAction(TuyaRfComponent *tuya_rf) : tuya_rf_(tuya_rf) {}
  TEMPLATABLE_VALUE(uint32_t, frequency)

  void play(const Ts &...x) override { this->tuya_rf_->set_frequency(this->frequency_.value(x...)); }

 protected:
  TuyaRfComponent *tuya_rf_;
};

template<typename... Ts> class FindFrequencyAction : public Action<Ts...> {
 public:
  FindFrequencyAction(TuyaRfComponent *tuya_rf) : tuya_rf_(tuya_rf) {}
  void set_range(uint32_t from, uint32_t to, uint32_t step) {
    this->from_ = from;
    this->to_ = to;
    this->step_ = step;
  }
  void set_duration(uint32_t duration_ms) { this->duration_ms_ = duration_ms; }
  void set_tune(bool tune) { this->tune_ = tune; }

  void play(const Ts &...x) override {
    this->tuya_rf_->find_frequency(this->from_, this->to_, this->step_, this->duration_ms_, this->tune_);
  }

 protected:
  TuyaRfComponent *tuya_rf_;
  uint32_t from_{0};
  uint32_t to_{0};
  uint32_t step_{0};
  uint32_t duration_ms_{0};
  bool tune_{true};
};

}  // namespace tuya_rf
}  // namespace esphome
