#include "tuya_rf.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include "radio.h"
#include "tuya_rf_polarity.h"
#include "tuya_rf_timing.h"
#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <new>
#ifdef USE_LIBRETINY
#if __has_include(<FreeRTOS.h>)
#include <FreeRTOS.h>
#include <task.h>
#endif
#if defined(LT_BK72XX) && !defined(LT_BK7231Q) && __has_include("bk_timer.h")
extern "C" {
#include "include.h"
#include "arm_arch.h"
#include "bk_timer.h"
}
#define TUYA_RF_TIMER_CLOCK
#endif

namespace esphome {
namespace tuya_rf {

static const char *const TAG = "tuya_rf";

#define UNSUPPORTED_FREQUENCY "The CMT2300A cannot use %.3f MHz, only 126.33-170, 189.5-340, 379-510 and 758-1020 MHz"

// How often the signal strength is read while receiving. One reading takes the
// bit-banged SPI about 0.1 ms.
static constexpr uint32_t LEVEL_INTERVAL_MS = 5;
// Above the noise by this much is a remote sending.
static constexpr int REMOTE_ABOVE_NOISE = 15;
// How often to say that something strong was heard without a code in it.
static constexpr uint32_t REPORT_INTERVAL_MS = 5000;
static constexpr uint32_t REPORT_PAUSE_MS = 60000;  // there are other remotes around
// Before a send: levels are read about every 0.5 ms. Without a remote in the last
// BUSY_MEMORY_MS a few are enough to notice one, no remote is silent for that long
// inside a frame. After one, it takes more than the pause between two of its frames.
static constexpr uint32_t QUIET_SAMPLE_US = 400;
static constexpr uint32_t QUIET_SAMPLES = 6;
static constexpr uint32_t QUIET_SAMPLES_AFTER_REMOTE = 30;
static constexpr uint32_t BUSY_MEMORY_MS = 100;
// Interrupts go off this long before the first mark of a frame, so that what WiFi does
// then doesn't delay it.
static constexpr uint32_t PAUSE_LOCKED_US = 1000;
// How often to look whether the radio still receives, and how long to leave one
// alone that does not come back.
static constexpr uint32_t CHECK_INTERVAL_MS = 5000;
static constexpr uint32_t CHECK_INTERVAL_FAILED_MS = 60000;
#ifdef USE_SENSOR
static constexpr uint32_t NOISE_FLOOR_INTERVAL_MS = 60000;
#endif

// The clock of the recorder, only with interrupts off.
static uint32_t IRAM_ATTR HOT edge_clock_us() {
#ifdef TUYA_RF_TIMER_CLOCK
  // LibreTiny runs the RTOS tick from timer 0.
  static timing::ForwardClock forward;
  const uint32_t now = timing::tick_clock(
      portTICK_PERIOD_MS * 1000, [] { return static_cast<uint32_t>(xTaskGetTickCount()); },
      [] { return (REG_READ(TIMER0_2_CTL) & TIMERCTL0_INT_BIT) != 0; },
      [] {
        REG_WRITE(TIMER0_2_READ_CTL, (TIMER0_2_READ_INDEX_0 << TIMER0_2_READ_INDEX_POSI) | TIMER0_2_READ_OP_BIT);
        for (int i = 0; i < 1000 && (REG_READ(TIMER0_2_READ_CTL) & TIMER0_2_READ_OP_BIT); i++) {
        }
        return static_cast<uint32_t>(REG_READ(TIMER0_2_READ_VALUE)) / (CFG_XTAL_FREQUENCE / 1000000);
      });
  return forward(now, portTICK_PERIOD_MS * 1000);
#else
  return micros();
#endif
}

void IRAM_ATTR HOT RemoteReceiverComponentStore::gpio_intr(RemoteReceiverComponentStore *arg) {
  arg->recorder.edge(edge_clock_us(), polarity::rx_carrier_on(arg->pin.digital_read()));
}

// Whether there is a radio. Without one ESPHome does not run loop(), so nothing that is
// started here would ever come to an end.
bool TuyaRfComponent::usable_() {
  if (!this->is_failed())
    return true;
  ESP_LOGE(TAG, "No radio was found when the device started. Fix its pins or supply and restart");
  return false;
}

void TuyaRfComponent::turn_on_receiver() {
  if (!this->usable_())
    return;
  this->end_scan_(false);
  if (this->receiver_disabled_) {
    this->receiver_disabled_ = false;
    this->set_receiver(true);
  } else {
    ESP_LOGD(TAG, "receiver already active");
    this->ensure_receiving_();
  }
}

void TuyaRfComponent::turn_off_receiver() {
  if (!this->usable_())
    return;
  this->end_scan_(false);
  if (!this->receiver_disabled_) {
    this->receiver_disabled_ = true;
    this->set_receiver(false);
  } else {
    ESP_LOGD(TAG, "receiver already disabled");
  }
}

bool TuyaRfComponent::set_frequency(uint32_t frequency) {
  if (!this->usable_())
    return false;
  this->end_scan_(false);
  if (RF_SetFrequency(frequency) != 0) {
    ESP_LOGE(TAG, UNSUPPORTED_FREQUENCY, frequency / 1e6f);
    return false;
  }
  if (frequency == this->frequency_) {
    if (!this->receiver_disabled_)
      this->ensure_receiving_();
    return true;
  }
  this->frequency_ = frequency;
  ESP_LOGD(TAG, "frequency set to %.3f MHz", frequency / 1e6f);
  this->level_.reset();
  // the new registers are loaded by StartTx/StartRx, restart the receiver if it is running
  if (!this->receiver_disabled_ && !this->transmitting_) {
    this->start_rx_();
  }
  return true;
}

bool TuyaRfComponent::set_radio_register(uint8_t address, uint8_t value) {
  if (!this->usable_() || RF_SetRegister(address, value) != 0)
    return false;
  this->end_scan_(false);
  if (!this->receiver_disabled_ && !this->transmitting_) {
    this->level_.reset();
    this->start_rx_();
  }
  return true;
}

void TuyaRfComponent::set_receiver(bool on) {
  if (on) {
    ESP_LOGD(TAG, "starting receiver");
    if (this->buffer_ == nullptr) {
      ESP_LOGD(TAG, "first time starting the receiver, allocating buffer");
      this->buffer_.reset(new (std::nothrow) int32_t[this->buffer_size_]);
      if (this->buffer_ == nullptr) {
        ESP_LOGE(TAG, "Cannot allocate the receive buffer (%" PRIu32 " entries); the receiver stays off",
                 this->buffer_size_);
        this->receiver_disabled_ = true;
        return;
      }
      this->store_.recorder.set_buffer(this->buffer_.get(), this->buffer_size_);
    }
    this->RemoteReceiverBase::pin_->attach_interrupt(RemoteReceiverComponentStore::gpio_intr, &this->store_,
                                                     gpio::INTERRUPT_ANY_EDGE);
    this->high_freq_.start();
    if (!this->transmitting_) {
      this->start_rx_();
    }
  } else {
    ESP_LOGD(TAG, "stopping receiver");
    if (!this->transmitting_) {
      this->go_standby_();
    }
    this->RemoteReceiverBase::pin_->detach_interrupt();
    this->high_freq_.stop();
  }
}

void TuyaRfComponent::setup() {
  this->RemoteTransmitterBase::pin_->setup();
  this->tx_pin_drive_(false);
  this->RemoteReceiverBase::pin_->setup();
  if (RF_SetFrequency(this->frequency_) != 0) {
    ESP_LOGE(TAG, UNSUPPORTED_FREQUENCY, this->frequency_ / 1e6f);
    this->mark_failed();
    return;
  }
  RF_SetReceiver(this->bandwidth_khz_, this->short_pulses_);
  // Fail loudly: a missing radio or wrong SPI pins used to show only as
  // nothing being sent or received.
  if (!RF_Detect()) {
    ESP_LOGE(TAG, "CMT2300A not found over SPI: check sclk_pin, mosi_pin, csb_pin and fcsb_pin");
    this->mark_failed();
    return;
  }

  this->store_.recorder.set_filter_us(this->filter_us_);
  this->store_.pin = this->RemoteReceiverBase::pin_->to_isr();
  auto &settings = this->decoder_.settings;
  settings.start_min_us = this->start_pulse_min_us_;
  settings.start_max_us = this->start_pulse_max_us_;
  settings.end_us = this->end_pulse_us_;
  settings.min_repeats = this->min_repeats_;
  // the buffer will be allocated the first time the receiver is enabled

  this->set_receiver(!this->receiver_disabled_);
}

void TuyaRfComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Tuya Rf:");
  LOG_PIN("  Sclk Pin: ", this->sclk_pin_);
  LOG_PIN("  Mosi Pin: ", this->mosi_pin_);
  LOG_PIN("  Csb Pin: ", this->csb_pin_);
  LOG_PIN("  Fcsb Pin: ", this->fcsb_pin_);
  LOG_PIN("  Tx Pin: ", this->RemoteTransmitterBase::pin_);
  LOG_PIN("  Rx Pin: ", this->RemoteReceiverBase::pin_);
  ESP_LOGCONFIG(TAG, "  Frequency: %.3f MHz", this->frequency_ / 1e6f);
  // The driver handles the module's signal polarity itself (tuya_rf_polarity.h):
  // `inverted:` on either data pin flips it a second time.
  if (this->RemoteReceiverBase::pin_->is_inverted() || this->RemoteTransmitterBase::pin_->is_inverted()) {
    ESP_LOGW(TAG, "  'inverted' is set on rx_pin or tx_pin: remove it, codes would be received/sent inverted");
  }
  ESP_LOGCONFIG(TAG, "  Buffer Size: %" PRIu32, this->buffer_size_);
  ESP_LOGCONFIG(TAG, "  Tolerance: %" PRIu32 "%s", this->tolerance_,
                (this->tolerance_mode_ == remote_base::TOLERANCE_MODE_TIME) ? " us" : "%");
  ESP_LOGCONFIG(TAG, "  Filter out pulses shorter than: %" PRIu32 " us", this->filter_us_);
  ESP_LOGCONFIG(TAG, "  Gap between two frames (start pulse): %" PRIu32 " to %" PRIu32 " us", this->start_pulse_min_us_,
                this->start_pulse_max_us_);
  ESP_LOGCONFIG(TAG, "  Gap that ends a press (end pulse): %" PRIu32 " us", this->end_pulse_us_);
  ESP_LOGCONFIG(TAG, "  Equal frames needed for a code: %" PRIu32 "%s", std::max<uint32_t>(2, this->min_repeats_),
                this->min_repeats_ == 1 ? ", or a single whole one" : "");
  if (this->min_snr_ > 0) {
    ESP_LOGCONFIG(TAG, "  Ignore codes less than %d dB above the noise", this->min_snr_);
  }
  ESP_LOGCONFIG(TAG, "  Receive bandwidth: %u kHz%s", this->bandwidth_khz_,
                this->short_pulses_ ? ", for short pulses" : "");
  if (this->wait_for_quiet_ms_ > 0) {
    ESP_LOGCONFIG(TAG, "  Before a send, wait for other remotes: up to %" PRIu32 " ms", this->wait_for_quiet_ms_);
  }
  if (this->receiver_disabled_) {
    ESP_LOGCONFIG(TAG, "  Receiver disabled");
  } else {
    ESP_LOGCONFIG(TAG, "  Receiver enabled");
  }
}

void TuyaRfComponent::await_target_time_() {
  const uint32_t current_time = micros();
  if (this->target_time_ == 0) {
    this->target_time_ = current_time;
  } else {
    while (!timing::time_reached(micros(), this->target_time_)) {
      // busy loop: interrupts may be off here, so no delayMicroseconds()
    }
  }
}

void TuyaRfComponent::mark_(uint32_t usec) {
  this->await_target_time_();
  this->RemoteTransmitterBase::pin_->digital_write(true);
  this->target_time_ += usec;
}

void TuyaRfComponent::space_(uint32_t usec) {
  this->await_target_time_();
  this->RemoteTransmitterBase::pin_->digital_write(false);
  this->target_time_ += usec;
}

// tx_pin is wired to the radio's GPIO1, which is the modulator input (DIN) only
// while transmitting; in rx mode the radio drives it (DCLK). As in CMOSTEK's
// AN142, the MCU side is an input except while a send runs; the pull-down keeps
// the line defined when neither side drives it (standby after a send).
void TuyaRfComponent::tx_pin_drive_(bool drive) {
  auto *pin = this->RemoteTransmitterBase::pin_;
  if (drive) {
    pin->digital_write(false);
    pin->pin_mode(gpio::FLAG_OUTPUT);
  } else {
    pin->digital_write(false);  // the level restored the next time it is an output
    pin->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLDOWN);
  }
}

// A radio that stops answering shows in the log and as the component's warning
// status in Home Assistant, and so does its return.
bool TuyaRfComponent::radio_result_(int res, const char *next) {
  if (res == 0) {
    if (this->status_has_warning())
      ESP_LOGI(TAG, "Radio: working again");
    this->status_clear_warning();
    return true;
  }
  ESP_LOGE(TAG, "Radio: the CMT2300A %s. %s",
           res == 1 ? "does not answer, check its pins and supply" : "does not change its mode, a power cycle may help",
           next);
  this->status_set_warning();
  return false;
}

bool TuyaRfComponent::start_rx_(bool same_press) {
  const int res = StartRx();
  // Last: the pin moved while the radio was being reset.
  this->restart_reception_(same_press);
  this->last_check_ = millis();
  this->check_interval_ = res == 0 ? CHECK_INTERVAL_MS : CHECK_INTERVAL_FAILED_MS;
  return this->radio_result_(res, this->receiver_disabled_ ? "Turn the receiver on to try again" : "Next try in 60 s");
}

void TuyaRfComponent::go_standby_() {
  const bool ok = CMT2300A_GoStby();
  if (!ok)
    RF_SetUpAgain();
  this->radio_result_(ok ? 0 : 2, "It is set up again when it is used next");
}

// Drops everything recorded and decoded so far. Whatever the pin did while the
// radio was not receiving is not part of a code. With `same_press` a button that was
// held before is taken to be held still: its code does not come again.
void TuyaRfComponent::restart_reception_(bool same_press) {
  {
    InterruptLock lock;
    this->store_.recorder.reset(edge_clock_us(),
                                polarity::rx_carrier_on(this->RemoteReceiverBase::pin_->digital_read()));
  }
  if (same_press) {
    this->decoder_.pause();
  } else {
    this->decoder_.reset();
  }
  this->level_.restart_peak();
}

int32_t clock_tick_us() {
#ifdef portTICK_PERIOD_MS
  return portTICK_PERIOD_MS * 1000;
#else
  return 2000;
#endif
}

void TuyaRfComponent::wait_us_(uint32_t usec) {
  this->pause_.start(micros());
  this->wait_pause_(usec);
}

// Until `usec` after pause_ was started.
void TuyaRfComponent::wait_pause_(uint32_t usec) {
  while (this->pause_.elapsed(micros()) < usec) {
    App.feed_wdt();
  }
}

// Reads the signal strength, and notes a remote that is sending.
int TuyaRfComponent::sample_level_() {
  const int dbm = RF_GetRssi();
  if (this->level_.known() && dbm - this->level_.noise_floor() >= REMOTE_ABOVE_NOISE) {
    this->last_busy_ = millis();
    this->was_busy_ = true;
  }
  return dbm;
}

// Two remotes at once and neither is understood: lets another one finish first, for
// wait_for_quiet at most. Returns the milliseconds it took.
uint32_t TuyaRfComponent::wait_for_quiet_() {
  if (this->wait_for_quiet_ms_ == 0 || this->receiver_disabled_ || !this->level_.known() || !RF_IsReceiving())
    return 0;
  const uint32_t start = millis();
  this->was_busy_ = this->was_busy_ && start - this->last_busy_ < BUSY_MEMORY_MS;
  // Counted in samples, not in time: see wait_us_() about the clock.
  for (uint32_t quiet = 0; quiet < (this->was_busy_ ? QUIET_SAMPLES_AFTER_REMOTE : QUIET_SAMPLES);) {
    if (millis() - start >= this->wait_for_quiet_ms_) {
      ESP_LOGD(TAG, "Another remote is still sending after %" PRIu32 " ms, not waiting any longer",
               this->wait_for_quiet_ms_);
      break;
    }
    const int above = this->sample_level_() - this->level_.noise_floor();
    quiet = above >= REMOTE_ABOVE_NOISE ? 0 : quiet + 1;
    this->wait_us_(QUIET_SAMPLE_US);
  }
  return millis() - start;
}

void IRAM_ATTR TuyaRfComponent::send_internal(uint32_t send_times, uint32_t send_wait) {
  if (!this->usable_())
    return;
  ESP_LOGD(TAG, "Sending remote code...");
  this->end_scan_(false);  // it left its own frequency in the radio

  // Spaces before the first mark and after the last need no exact timing.
  const auto &items = this->RemoteTransmitterBase::temp_.get_data();
  size_t first = 0, last = items.size();
  uint32_t space_before = 0, space_after = 0;
  while (first < last && !polarity::tx_carrier_on(items[first]))
    space_before -= items[first++];
  while (last > first && !polarity::tx_carrier_on(items[last - 1]))
    space_after -= items[--last];

  const uint32_t waited = this->wait_for_quiet_();
  const uint32_t started = millis();

  // Radio setup runs with interrupts enabled: RF_Init() waits with delay() and
  // millis() based timeouts, which need the RTOS tick.
  this->transmitting_ = true;
  int res = StartTx();
  if (res != 0)
    res = StartTx();
  if (!this->radio_result_(res, "The code was not sent")) {
    this->transmitting_ = false;
    // Back to receiving, or one failed send would leave the receiver deaf.
    if (!this->receiver_disabled_ && this->start_rx_(true))
      this->status_set_warning();
    return;
  }
  const uint32_t switched = millis() - started;
  // GPIO1 is the radio's DIN now; the pull-down held it low (carrier off) so far.
  this->tx_pin_drive_(true);

  // Lead-in with the carrier off; the timing of this gap is not critical.
  this->pause_.start(micros());
  uint32_t pause = 4700 - 2200 + space_before;
  for (uint32_t i = 0; i < send_times; i++) {
    // Interrupts stay on for most of the pause: time for WiFi.
    if (pause > PAUSE_LOCKED_US)
      this->wait_pause_(pause - PAUSE_LOCKED_US);
    {
      // Off up to the last mark, where the edges need exact timing. Re-anchored every
      // frame, the clock may have jumped (timing::PauseTimer).
      InterruptLock lock;
      // Low already. Without it the first mark starts up to 40 us late: after WiFi ran,
      // the code that sets the pin has to come from flash again.
      this->RemoteTransmitterBase::pin_->digital_write(false);
      this->wait_pause_(pause);
      this->target_time_ = 0;
      for (size_t k = first; k < last; k++) {
        const int32_t item = items[k];
        if (polarity::tx_carrier_on(item)) {
          this->mark_(item);
        } else {
          this->space_(-item);
        }
        App.feed_wdt();
      }
      this->space_(0);  // the last item ends: carrier off
      this->pause_.start(micros());
    }
    pause = space_after + send_wait + space_before;
  }
  this->wait_pause_(space_after + 2000);

  this->transmitting_ = false;
  this->tx_pin_drive_(false);  // before the radio may drive GPIO1 again (rx mode)
  if (this->receiver_disabled_) {
    this->go_standby_();
  } else {
    // An automation may have sent this because a code came in, its button still held.
    this->start_rx_(true);
  }
  ESP_LOGD(TAG, "Sent. Waited %" PRIu32 " ms for other remotes, the radio took %" PRIu32 " ms to switch", waited,
           switched);
}

/*
Without a remote sending, the rf input is noise: random edges all the time. The
recorder (interrupt) drops spikes, the decoder splits the rest into frames and
keeps what looks like a code and comes more than once (tuya_rf_receive.h):

  - a frame starts with a gap (carrier off) between start_pulse_min_us_ and
    start_pulse_max_us_, and the next such gap ends it.

  - after a transmission the cmt2300a stays quiet for about 90 ms, a gap of
    end_pulse_us_ ends the press.
*/
void TuyaRfComponent::loop() {
  if (this->scan_state_.active()) {
    this->scan_();
  } else if (!this->receiver_disabled_) {
    this->receive_();
    this->check_radio_();
  }
}

void TuyaRfComponent::receive_() {
  auto &recorder = this->store_.recorder;
  int32_t running;
  {
    InterruptLock lock;
    running = recorder.settle(edge_clock_us(), polarity::rx_carrier_on(this->RemoteReceiverBase::pin_->digital_read()));
  }

  const uint32_t now = millis();
  if (now - this->last_level_ >= LEVEL_INTERVAL_MS) {
    this->last_level_ = now;
    const int dbm = this->sample_level_();
    this->level_.sample(dbm);
    if (this->level_.known())
      this->strongest_ = std::max(this->strongest_, dbm - this->level_.noise_floor());
  }
  this->report_unheard_();
#ifdef USE_SENSOR
  if (this->noise_floor_sensor_ != nullptr && now - this->last_publish_ >= NOISE_FLOOR_INTERVAL_MS &&
      this->level_.known()) {
    this->last_publish_ = now;
    this->noise_floor_sensor_->publish_state(this->level_.noise_floor());
  }
#endif

  // Not `now`: last_busy_ may be later.
  this->decoder_.set_loud(this->was_busy_ && millis() - this->last_busy_ < BUSY_MEMORY_MS);
  int32_t timing;
  bool any = false;
  while (recorder.pop(timing)) {
    any = true;
    this->decoder_.set_strong(this->level_.above_noise() >= REMOTE_ABOVE_NOISE);
    if (this->decoder_.feed(timing))
      this->code_received_();
    // The strength of a code is that of its press, not of the noise before it.
    if (this->decoder_.frames() != this->last_frame_) {
      this->last_frame_ = this->decoder_.frames();
      if (!this->decoder_.in_press())
        this->level_.restart_peak();
    }
  }
  this->decoder_.set_strong(this->level_.above_noise() >= REMOTE_ABOVE_NOISE);
  // `running` is from before those timings.
  if (!any && this->decoder_.idle(running))
    this->code_received_();
  this->log_missed_();
}

// For a remote that is heard but not understood: what was not enough for a code.
void TuyaRfComponent::log_missed_() {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_DEBUG
  receive::CodeDecoder::End end;
  if (this->decoder_.take_end(end)) {
    ESP_LOGD(TAG, "Button released: %" PRIu32 " frames, %s for %" PRIu32 " ms%s", end.frames,
             end.silence_us != 0 ? "silence" : "no good frame",
             (end.silence_us != 0 ? end.silence_us : end.quiet_us) / 1000, end.loud ? ", signal still there" : "");
  }
  std::vector<int32_t> frames[2];
  this->decoder_.take_missed(frames[0], frames[1]);
  if (frames[1].empty())
    return;
  ESP_LOGD(TAG, "Not enough for a code, two frames of it have to be equal:");
  for (const auto &frame : frames) {
    char text[200];
    size_t at = 0;
    for (size_t i = 0; i < frame.size(); i++) {
      at += snprintf(text + at, sizeof(text) - at, " %" PRId32, frame[i]);
      if (at > sizeof(text) - 12 || i + 1 == frame.size()) {
        ESP_LOGD(TAG, " %s%s", text, i + 1 == frame.size() ? " ." : "");
        at = 0;
      }
    }
  }
#endif
}

// Keeps what other people's remotes cause from filling the log.
bool TuyaRfComponent::may_say_() {
  const uint32_t now = millis();
  if (this->last_said_ != 0 && now - this->last_said_ < REPORT_PAUSE_MS)
    return false;
  this->last_said_ = now;
  return true;
}

// Tells a remote that is heard but not understood from one that is not heard at all.
void TuyaRfComponent::report_unheard_() {
  const uint32_t now = millis();
  if (now - this->last_report_ < REPORT_INTERVAL_MS)
    return;
  this->last_report_ = now;
  if (!this->heard_code_ && this->strongest_ >= REMOTE_ABOVE_NOISE && this->may_say_()) {
    ESP_LOGI(TAG,
             "Something %d dB above the noise was heard, but no code in it. If that was your remote, see "
             "\"if a remote isn't received\" in the README",
             this->strongest_);
  }
  this->strongest_ = 0;
  this->heard_code_ = this->decoder_.in_press();  // one that goes on belongs to the next report too
}

void TuyaRfComponent::code_received_() {
  this->heard_code_ = true;
  const int above = this->level_.above_noise();
  if (this->min_snr_ > 0 && this->level_.known() && this->level_.has_peak() && above < this->min_snr_) {
    if (this->may_say_())
      ESP_LOGI(TAG, "Code ignored: %d dB above the noise, min_snr asks for %d", above, this->min_snr_);
    return;
  }
  const auto &code = this->decoder_.code();
  char level[48] = "";
  if (this->level_.has_peak() && this->level_.known()) {
    snprintf(level, sizeof(level), ", %d dBm, %d dB above the noise", this->level_.peak(), above);
  } else if (this->level_.has_peak()) {
    snprintf(level, sizeof(level), ", %d dBm", this->level_.peak());
  }
  const auto timings = static_cast<unsigned>(code.size() - 1);
  if (this->decoder_.repeats() > 1) {
    ESP_LOGI(TAG, "Code received: %u timings, confirmed by %" PRIu32 " equal frames, %.2f MHz%s", timings,
             this->decoder_.repeats(), this->frequency_ / 1e6f, level);
  } else {
    ESP_LOGI(TAG, "Code received: %u timings, from a single frame, %.2f MHz%s", timings, this->frequency_ / 1e6f,
             level);
  }
#ifdef USE_SENSOR
  if (this->signal_strength_sensor_ != nullptr && this->level_.has_peak())
    this->signal_strength_sensor_->publish_state(this->level_.peak());
  if (this->snr_sensor_ != nullptr && this->level_.known() && this->level_.has_peak())
    this->snr_sensor_->publish_state(above);
#endif
  this->RemoteReceiverBase::temp_.assign(code.begin(), code.end());
  this->call_listeners_dumpers_();
}

void TuyaRfComponent::check_radio_() {
  if (millis() - this->last_check_ >= this->check_interval_ && !this->decoder_.in_press())
    this->ensure_receiving_();
}

// A radio that lost its supply for a moment or missed a command looks like a quiet
// room. Restart one that is not in receive mode.
void TuyaRfComponent::ensure_receiving_() {
  this->last_check_ = millis();
  if (RF_IsReceiving())
    return;
  ESP_LOGW(TAG, "Radio: not receiving any more, restarting it");
  this->status_set_warning();  // until start_rx_() reports it working again
  RF_SetUpAgain();
  this->start_rx_();
}

void TuyaRfComponent::find_frequency(uint32_t from, uint32_t to, uint32_t step, uint32_t duration_ms, bool tune) {
  if (!this->usable_())
    return;
  this->end_scan_(false);
  // From a clean start; after that only the frequency changes from step to step.
  if (RF_SetFrequency(from) != 0 || !this->start_rx_()) {
    RF_SetFrequency(this->frequency_);
    if (!this->receiver_disabled_)
      this->start_rx_();
    return;
  }
  this->scan_state_.start(from, to, step);
  this->scan_duration_ = duration_ms;
  this->scan_tune_ = tune;
  ESP_LOGI(TAG, "Looking for a remote from %.2f to %.2f MHz: hold its button for %" PRIu32 " s", from / 1e6f, to / 1e6f,
           duration_ms / 1000);
  this->scan_high_freq_.start();
  this->scan_started_ = this->scan_tuned_ = millis();
}

void TuyaRfComponent::scan_() {
  const uint32_t now = millis();
  // The first milliseconds after a change belong to the PLL and the filters.
  if (now - this->scan_tuned_ >= 2 && now != this->last_level_) {
    this->last_level_ = now;
    this->scan_state_.sample(RF_GetRssi());
  }
  if (now - this->scan_tuned_ < signal::FrequencyScan::STEP_MS)
    return;
  this->scan_state_.next();
  if (now - this->scan_started_ >= this->scan_duration_ && this->scan_state_.sweeps() > 0) {
    this->end_scan_(true);
    return;
  }
  RF_SetFrequency(this->scan_state_.frequency());
  if (RF_Retune() != 0 && !this->start_rx_()) {
    this->end_scan_(false);
    return;
  }
  this->scan_tuned_ = millis();
}

// Ends a search on every way out of it: the radio goes back to the configured
// frequency, or to the one found, and to what it did before.
void TuyaRfComponent::end_scan_(bool finished) {
  if (!this->scan_state_.active())
    return;
  this->level_.reset();
  if (finished) {
    const auto result = this->scan_state_.result();
    for (size_t i = 0; i < this->scan_state_.steps(); i++) {
      // One bar character for every 3 dB over the noise, and only the steps that
      // stand out: a hundred lines at once would hold up everything else.
      const int bar = std::min(20, (this->scan_state_.peak(i) - result.noise) / 3);
      if (bar >= 2) {
        ESP_LOGD(TAG, "  %7.2f MHz %4d dBm %.*s", this->scan_state_.frequency(i) / 1e6f, this->scan_state_.peak(i), bar,
                 "####################");
      }
    }
    this->level_.reset(result.noise);  // the button may be held still
    if (!result.found) {
      ESP_LOGW(TAG,
               "No remote heard (strongest: %d dBm, noise: %d dBm). Hold the button from start to end, close by. "
               "Or try another range: some remotes send around 315 or 868 MHz",
               result.peak, result.noise);
    } else {
      ESP_LOGI(TAG, "Remote heard at about %.2f MHz: %d dBm, %d dB above the noise", result.frequency / 1e6f,
               result.peak, result.peak - result.noise);
      if (this->scan_tune_) {
        this->frequency_ = result.frequency;
        ESP_LOGI(TAG, "Using %.2f MHz until the next restart; set `frequency:` to keep it%s", result.frequency / 1e6f,
                 this->receiver_disabled_ ? ". The receiver is off, turn it on to listen" : "");
      }
    }
  } else {
    ESP_LOGW(TAG, "The search for a remote was ended before it was done");
  }
  this->scan_state_.stop();
  this->scan_high_freq_.stop();
  RF_SetFrequency(this->frequency_);
  if (this->receiver_disabled_) {
    this->go_standby_();
  } else {
    this->start_rx_();
  }
}

}  // namespace tuya_rf
}  // namespace esphome

#endif
