#pragma once
// A model of what the CMT2300A does to a signal before it reaches rx_pin, so the
// receivers can be compared at a known signal level. It is a model: the chip's
// OOK demodulator is not documented. Its constants are set so that its
// noise resembles real_noise.h and a strong signal keeps the output quiet for
// about 90 ms after it ends, as the README describes (bench --model prints both).
//
//   carrier + receiver noise -> envelope -> moving average -> compare with the
//   middle between noise and signal, held for a while after the signal ends, or
//   with a floor just above the noise when there is none
//
// It keeps pulse widths as they are, as the captures in tuya.yaml show the chip does
// (they differ from the codes the stock firmware learned by about 20 us).

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace radio_model {

/// Fast repeatable random numbers (xoshiro128++).
class Random {
 public:
  explicit Random(uint32_t seed) {
    for (uint32_t &word : this->s_) {
      seed += 0x9E3779B9u;
      uint32_t z = (seed ^ (seed >> 16)) * 0x85EBCA6Bu;
      z = (z ^ (z >> 13)) * 0xC2B2AE35u;
      word = z ^ (z >> 16);
    }
  }
  uint32_t next() {
    const uint32_t result = rotl(this->s_[0] + this->s_[3], 7) + this->s_[0];
    const uint32_t t = this->s_[1] << 9;
    this->s_[2] ^= this->s_[0];
    this->s_[3] ^= this->s_[1];
    this->s_[1] ^= this->s_[2];
    this->s_[0] ^= this->s_[3];
    this->s_[2] ^= t;
    this->s_[3] = rotl(this->s_[3], 11);
    return result;
  }
  /// Evenly spread over (0, 1).
  float uniform() { return (static_cast<float>(this->next() >> 8) + 0.5f) / 16777216.0f; }
  uint32_t below(uint32_t n) { return this->next() % n; }
  /// A pair of normal deviates with variance 1.
  void normal(float &a, float &b) {
    const float r = std::sqrt(-2.0f * std::log(this->uniform()));
    const float phi = 6.2831853f * this->uniform();
    a = r * std::cos(phi);
    b = r * std::sin(phi);
  }

 protected:
  static uint32_t rotl(uint32_t x, int k) { return (x << k) | (x >> (32 - k)); }
  uint32_t s_[4];
};

class Demodulator {
 public:
  static constexpr uint32_t STEP_US = 16;
  static constexpr float NOISE = 0.886f;      // mean amplitude of noise with 1 rms
  static constexpr uint32_t WINDOW = 10;      // steps averaged; set for the pulse widths of real noise
  static constexpr float FLOOR = 0.95f;       // threshold without a signal (mean noise: 0.89), same
  static constexpr uint32_t HOLD_US = 85000;  // a signal keeps its threshold this long after it ends

  /// One step: the received amplitude (noise: 1 rms). Returns the pin's level.
  bool step(float amplitude) {
    this->sum_ += amplitude - this->window_[this->at_];
    this->window_[this->at_] = amplitude;
    this->at_ = (this->at_ + 1) % WINDOW;
    const float level = this->sum_ / WINDOW;
    if (level > this->peak_ * 0.8f) {
      this->peak_ = std::max(this->peak_, level);
      this->hold_ = HOLD_US / STEP_US;
    } else if (this->hold_ > 0) {
      this->hold_--;
    } else {
      this->peak_ *= 0.99f;
    }
    // Every width in the recorded noise is a multiple of about 31 us and none is
    // below 6 of them: the chip updates its output at 32 kHz (every second step
    // here) and waits for a level to last.
    this->tick_ = !this->tick_;
    if (this->tick_) {
      const float threshold = this->peak_ > 2 * NOISE ? (this->peak_ + NOISE) / 2 : FLOOR;
      const bool high = level > threshold;
      this->lasted_ = high == this->out_ ? 0 : this->lasted_ + 1;
      if (this->lasted_ >= 6) {
        this->out_ = high;
        this->lasted_ = 0;
      }
    }
    return this->out_;
  }

 protected:
  float window_[WINDOW]{};
  uint32_t at_{0};
  float sum_{0};
  float peak_{0};
  uint32_t hold_{0};
  uint32_t lasted_{0};
  bool tick_{false};
  bool out_{false};
};

}  // namespace radio_model
