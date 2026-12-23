#pragma once
// The receiver this one replaces, for comparison: gpio_intr() and loop() of
// tuya_rf_libretiny.cpp at 3e8a420 with their logic unchanged, line by line. Only
// the pin, the clock, the logging and the listener call are replaced.

#include <cstdint>
#include <vector>

namespace old_receiver {

// The parts of tuya_rf_polarity.h at 3e8a420 it used.
namespace polarity {

inline bool isr_accepts(bool level, uint32_t next_index) { return level == (next_index % 2 != 0); }
inline int32_t rx_sign(uint32_t index) { return index % 2 == 0 ? -1 : 1; }

template<typename Buffer, typename Push>
int32_t ring_to_timings(const Buffer &buffer, uint32_t size, uint32_t &read_at, uint32_t end_at, Push push) {
  uint32_t prev = read_at;
  read_at = (read_at + 1) % size;
  int32_t sign = rx_sign(read_at);
  while (prev != end_at) {
    const int32_t delta = static_cast<int32_t>(buffer[read_at] - buffer[prev]);
    push(sign * delta, prev, read_at);
    prev = read_at;
    read_at = (read_at + 1) % size;
    sign = -sign;
  }
  read_at = (size + read_at - 1) % size;
  return sign;
}

}  // namespace polarity

struct Store {
  std::vector<uint32_t> buffer;
  uint32_t buffer_write_at{0};
  uint32_t buffer_read_at{0};
  uint32_t buffer_size{1000};
  uint32_t filter_us{50};
};

class Receiver {
 public:
  Store store_;
  uint32_t start_pulse_min_us_{6000};
  uint32_t start_pulse_max_us_{10000};
  uint32_t end_pulse_us_{50000};
  bool receive_started_{false};
  uint32_t old_write_at_{0};
  std::vector<int32_t> temp_;

  // set_receiver(true): `carrier` is the pin's level.
  void start(bool carrier) {
    auto &s = this->store_;
    if (s.buffer.empty())
      s.buffer.assign(s.buffer_size, 0);
    const bool digital_read = carrier;
    if (!digital_read) {
      s.buffer_write_at = s.buffer_read_at = 1;
    } else {
      s.buffer_write_at = s.buffer_read_at = 0;
    }
  }

  // gpio_intr()
  void edge(uint32_t now, bool carrier) {
    auto *arg = &this->store_;
    const uint32_t next = (arg->buffer_write_at + 1) % arg->buffer_size;
    const bool level = !carrier;
    if (!polarity::isr_accepts(level, next))
      return;
    if (next == arg->buffer_read_at)
      return;
    const uint32_t last_change = arg->buffer[arg->buffer_write_at];
    const uint32_t time_since_change = now - last_change;
    if (time_since_change <= arg->filter_us)
      return;
    arg->buffer[arg->buffer_write_at = next] = now;
  }

  // loop(): true when it calls the listeners with temp_.
  bool loop() {
    auto &s = this->store_;
    const uint32_t write_at = s.buffer_write_at;
    const uint32_t dist = (s.buffer_size + write_at - s.buffer_read_at) % s.buffer_size;
    if (dist <= 1)
      return false;
    bool receive_end = false;
    if (receive_started_ && dist >= s.buffer_size - 5) {
      receive_started_ = false;
      s.buffer_read_at = s.buffer_write_at;
      old_write_at_ = s.buffer_read_at;
      return false;
    }
    uint32_t new_write_at = old_write_at_;
    while (new_write_at != write_at) {
      uint32_t prev;
      if (new_write_at == 0) {
        prev = s.buffer_size - 1;
      } else {
        prev = new_write_at - 1;
      }
      uint32_t diff = s.buffer[new_write_at] - s.buffer[prev];
      if (new_write_at % 2 == 0) {
        if (diff >= this->start_pulse_min_us_) {
          if (diff >= this->end_pulse_us_) {
            if (receive_started_) {
              receive_end = true;
              new_write_at = prev;
              break;
            }
          } else if (diff < this->start_pulse_max_us_) {
            s.buffer_read_at = prev;
            receive_started_ = true;
          }
        }
      } else if (receive_started_ && diff >= this->start_pulse_min_us_) {
        receive_started_ = false;
      }
      if (!receive_started_) {
        s.buffer_read_at = prev;
      }
      new_write_at = (new_write_at + 1) % s.buffer_size;
    }
    old_write_at_ = new_write_at;
    if (!receive_end)
      return false;
    receive_started_ = false;
    this->temp_.clear();
    uint32_t read_at = s.buffer_read_at;
    const int32_t end_sign =
        polarity::ring_to_timings(s.buffer, s.buffer_size, read_at, new_write_at,
                                  [&](int32_t timing, uint32_t, uint32_t) { this->temp_.push_back(timing); });
    s.buffer_read_at = read_at;
    this->temp_.push_back(this->end_pulse_us_ * end_sign);
    return true;
  }
};

}  // namespace old_receiver
