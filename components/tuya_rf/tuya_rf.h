#pragma once

#include "esphome/components/remote_base/remote_base.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#include "globals.h"
#include "tuya_rf_receive.h"
#include "tuya_rf_signal.h"
#include "tuya_rf_timing.h"
#include <memory>
#include <vector>

namespace esphome {
namespace tuya_rf {

/// The step in which the clock can jump, see timing::PauseTimer.
int32_t clock_tick_us();

#if defined(USE_LIBRETINY)
struct RemoteReceiverComponentStore {
  static void gpio_intr(RemoteReceiverComponentStore *arg);

  receive::EdgeRecorder recorder;
  ISRInternalGPIOPin pin;
};
#endif

class TuyaRfComponent : public remote_base::RemoteTransmitterBase,
                        public remote_base::RemoteReceiverBase,
                        public Component {
 public:
  explicit TuyaRfComponent(InternalGPIOPin *sclk_pin, InternalGPIOPin *mosi_pin, InternalGPIOPin *csb_pin,
                           InternalGPIOPin *fcsb_pin, InternalGPIOPin *tx_pin, InternalGPIOPin *rx_pin)
      : remote_base::RemoteTransmitterBase(tx_pin), remote_base::RemoteReceiverBase(rx_pin), pause_(clock_tick_us()) {
    this->sclk_pin_ = sclk_pin;
    this->mosi_pin_ = mosi_pin;
    this->csb_pin_ = csb_pin;
    this->fcsb_pin_ = fcsb_pin;
    tuya_sclk = this->sclk_pin_->get_pin();
    tuya_mosi = this->mosi_pin_->get_pin();
    tuya_csb = this->csb_pin_->get_pin();
    tuya_fcsb = this->fcsb_pin_->get_pin();
  }
  void setup() override;

  void dump_config() override;
  void loop() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_receiver_disabled(bool receiver_disabled) { this->receiver_disabled_ = receiver_disabled; }
  void set_buffer_size(uint32_t buffer_size) { this->buffer_size_ = buffer_size; }
  void set_filter_us(uint32_t filter_us) { this->filter_us_ = filter_us; }
  void set_start_pulse_min_us(uint32_t start_pulse_min_us) { this->start_pulse_min_us_ = start_pulse_min_us; }
  void set_start_pulse_max_us(uint32_t start_pulse_max_us) { this->start_pulse_max_us_ = start_pulse_max_us; }
  void set_end_pulse_us(uint32_t end_pulse_us) { this->end_pulse_us_ = end_pulse_us; }
  void set_min_repeats(uint32_t min_repeats) { this->min_repeats_ = min_repeats; }
  void set_min_snr(int min_snr) { this->min_snr_ = min_snr; }
  void set_bandwidth(uint16_t khz) { this->bandwidth_khz_ = khz; }
  void set_short_pulses(bool short_pulses) { this->short_pulses_ = short_pulses; }
  void set_wait_for_quiet(uint32_t ms) { this->wait_for_quiet_ms_ = ms; }
#ifdef USE_SENSOR
  void set_signal_strength_sensor(sensor::Sensor *sensor) { this->signal_strength_sensor_ = sensor; }
  void set_snr_sensor(sensor::Sensor *sensor) { this->snr_sensor_ = sensor; }
  void set_noise_floor_sensor(sensor::Sensor *sensor) { this->noise_floor_sensor_ = sensor; }
#endif
  void set_initial_frequency(uint32_t frequency) { this->frequency_ = frequency; }
  void turn_on_receiver();
  void turn_off_receiver();
  bool set_frequency(uint32_t frequency);
  /// For experiments from a lambda, see RF_SetRegister() in radio.c.
  bool set_radio_register(uint8_t address, uint8_t value);
  /// Listens on every `step` from `from` to `to` for `duration_ms` while a remote's
  /// button is held, logs where it was heard, and goes there if `tune` is set.
  void find_frequency(uint32_t from, uint32_t to, uint32_t step, uint32_t duration_ms, bool tune);

 protected:
  void send_internal(uint32_t send_times, uint32_t send_wait) override;

  void mark_(uint32_t usec);

  void space_(uint32_t usec);

  void await_target_time_();
  void wait_us_(uint32_t usec);
  void wait_pause_(uint32_t usec);
  uint32_t wait_for_quiet_();
  int sample_level_();
  bool radio_result_(int res, const char *next);
  void go_standby_();
  bool start_rx_(bool same_press = false);
  void restart_reception_(bool same_press);
  void receive_();
  void code_received_();
  void log_missed_();
  bool usable_();
  void report_unheard_();
  bool may_say_();
  void check_radio_();
  void ensure_receiving_();
  void scan_();
  void end_scan_(bool finished);
  void tx_pin_drive_(bool drive);
  void set_receiver(bool on);
  uint32_t target_time_;
  timing::PauseTimer pause_;
#if defined(USE_LIBRETINY)
  RemoteReceiverComponentStore store_;
  HighFrequencyLoopRequester high_freq_;
  HighFrequencyLoopRequester scan_high_freq_;
#endif

  InternalGPIOPin *sclk_pin_;
  InternalGPIOPin *mosi_pin_;
  InternalGPIOPin *csb_pin_;
  InternalGPIOPin *fcsb_pin_;

  bool receiver_disabled_{false};
  uint32_t buffer_size_{};
  uint32_t filter_us_{50};
  uint32_t start_pulse_min_us_{6000};
  uint32_t start_pulse_max_us_{49999};
  uint32_t end_pulse_us_{50000};
  uint32_t frequency_{433920000};

  uint32_t min_repeats_{1};
  int min_snr_{0};
  uint32_t wait_for_quiet_ms_{200};
  uint16_t bandwidth_khz_{100};
  bool short_pulses_{false};

  bool transmitting_{false};
  std::unique_ptr<int32_t[]> buffer_;  // allocated the first time the receiver is on
  receive::CodeDecoder decoder_;
  signal::SignalLevel level_;
  uint32_t last_frame_{0};   // decoder_.frames() when the peak level was restarted
  uint32_t last_level_{0};   // millis() of the last level sample
  uint32_t last_busy_{0};    // millis() when a remote was last heard sending
  bool was_busy_{false};     // whether last_busy_ means anything
  uint32_t last_check_{0};   // millis() of the last look at the radio
  uint32_t last_report_{0};  // millis() when report_unheard_() last looked
  int strongest_{0};         // dB above the noise since then
  bool heard_code_{false};   // since then
  uint32_t last_said_{0};
  uint32_t check_interval_{0};

#ifdef USE_SENSOR
  sensor::Sensor *signal_strength_sensor_{nullptr};
  sensor::Sensor *snr_sensor_{nullptr};
  sensor::Sensor *noise_floor_sensor_{nullptr};
  uint32_t last_publish_{0};
#endif

  signal::FrequencyScan scan_state_;
  uint32_t scan_started_{0};
  uint32_t scan_duration_{0};
  uint32_t scan_tuned_{0};  // millis() when the radio went to the present step
  bool scan_tune_{false};
};

}  // namespace tuya_rf
}  // namespace esphome
