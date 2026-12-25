#pragma once
// Signal strength of tuya_rf: how far a code stood above the noise, and on which
// frequency a remote sends. Free of ESPHome includes and hardware access so it can
// be tested on the host (tests/test_signal.cpp). All levels are the CMT2300A's RSSI
// in dBm.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace esphome {
namespace tuya_rf {
namespace signal {

/// Tracks the noise floor and the strength of what is being received.
class SignalLevel {
 public:
  /// Forgets the noise floor, after a change of frequency.
  void reset() {
    this->samples_ = 0;
    this->floor_ = 0;
    this->restart_peak();
  }
  /// The same when the noise there is known, as after a search.
  void reset(int noise) {
    this->samples_ = SETTLE;
    this->floor_ = noise * SCALE;
    this->skipped_ = 0;
    this->restart_peak();
  }
  void restart_peak() { this->peak_ = INT16_MIN; }

  void sample(int dbm) {
    this->peak_ = std::max<int>(this->peak_, dbm);
    if (this->samples_ < SETTLE) {
      this->first_[this->samples_++] = dbm;
      if (this->samples_ == SETTLE) {
        // A button may be held already: take what is heard between its pulses.
        std::sort(this->first_, this->first_ + SETTLE);
        this->floor_ = this->first_[SETTLE / 8] * SCALE;
      }
      return;
    }
    // A small step towards every sample, as rtl_433 estimates its noise level: it
    // ends at the median. A smaller one towards a remote, whose button may be held for
    // long, and a larger one back when that was taken for the noise.
    const int above = dbm - this->floor_ / SCALE;
    if (above >= FAR_DB) {
      if (++this->skipped_ < 16)
        return;
      this->skipped_ = 0;
    }
    this->floor_ += dbm * SCALE > this->floor_ ? 1 : above <= -FAR_DB ? -8 : -1;
  }

  /// Whether enough was heard for the floor to mean something.
  bool known() const { return this->samples_ >= SETTLE; }
  int noise_floor() const { return this->floor_ / SCALE; }
  bool has_peak() const { return this->peak_ != INT16_MIN; }
  int peak() const { return this->peak_; }
  /// The strongest sample since restart_peak(), over the noise. 0 while unknown.
  int above_noise() const { return this->known() && this->has_peak() ? this->peak_ - this->noise_floor() : 0; }

 protected:
  static constexpr int SCALE = 64;  // floor_ is in 1/64 dB
  static constexpr int SETTLE = 32;
  static constexpr int FAR_DB = 15;
  int samples_{0};
  int16_t first_[SETTLE]{};
  int floor_{0};
  int skipped_{0};
  int peak_{INT16_MIN};
};

/// Finds the frequency of a remote whose button is held: listens on one frequency
/// after the other, over and over. The remote pauses between pulses and frames, so a
/// single look can miss it. And a sensor that sends for half a second now and then is
/// not the remote: what counts is the level a step kept for a while.
class FrequencyScan {
 public:
  struct Result {
    bool found;
    uint32_t frequency;
    int peak;
    int noise;
  };
  /// A remote has to stand out by this much. rtl_433 asks for 9 dB.
  static constexpr int MIN_ABOVE_NOISE = 10;
  static constexpr size_t MAX_STEPS = 100;
  /// How long to listen on one step: longer than most remotes pause between two frames.
  /// Every step gets its turn several times.
  static constexpr uint32_t STEP_MS = 25;
  static constexpr uint32_t HELD_MS = 2000;

  /// Listens on `from`, `from` + `step`, ... up to `to`.
  void start(uint32_t from, uint32_t to, uint32_t step) {
    this->from_ = from;
    this->step_ = std::max<uint32_t>(step, 1);
    const size_t steps = to > from ? (to - from) / this->step_ + 1 : 1;
    this->steps_ = std::min(steps, MAX_STEPS);
    this->levels_.assign(1, SILENT);
    this->at_ = 0;
    this->sweeps_ = 0;
    this->active_ = true;
  }
  void stop() {
    this->active_ = false;
    this->levels_.clear();
  }
  bool active() const { return this->active_; }

  /// The frequency to listen on now.
  uint32_t frequency() const { return this->frequency(this->at_); }
  uint32_t frequency(size_t step) const { return this->from_ + step * this->step_; }
  void sample(int dbm) { this->levels_.back() = std::max<int>(this->levels_.back(), dbm); }
  void next() {
    this->levels_.push_back(SILENT);
    if (++this->at_ < this->steps_)
      return;
    this->at_ = 0;
    this->sweeps_++;
  }
  /// How often the whole range was heard.
  uint32_t sweeps() const { return this->sweeps_; }
  size_t steps() const { return this->steps_; }
  /// The level this step kept for HELD_MS: that it reached in three of four sweeps in a
  /// row.
  int peak(size_t step) const {
    const size_t sweeps = this->levels_.size() / this->steps_;
    const size_t wanted = std::max<size_t>(3, (HELD_MS + this->steps_ * STEP_MS - 1) / (this->steps_ * STEP_MS));
    const size_t held = std::min(sweeps, wanted);
    const size_t rank = (3 * held + 3) / 4;
    int best = SILENT;
    std::vector<int16_t> levels(held);
    for (size_t first = 0; held > 0 && first + held <= sweeps; first++) {
      for (size_t i = 0; i < held; i++)
        levels[i] = this->levels_[(first + i) * this->steps_ + step];
      std::nth_element(levels.begin(), levels.begin() + rank - 1, levels.end(), std::greater<int16_t>());
      best = std::max<int>(best, levels[rank - 1]);
    }
    return best;
  }

  Result result() const {
    // Most of the range has no remote in it: its lower half is the noise.
    std::vector<int16_t> peaks(this->steps_);
    for (size_t i = 0; i < peaks.size(); i++)
      peaks[i] = this->peak(i);
    std::vector<int16_t> sorted = peaks;
    std::sort(sorted.begin(), sorted.end());
    const int noise = sorted[sorted.size() / 4];
    const size_t top = std::max_element(peaks.begin(), peaks.end()) - peaks.begin();
    const int peak = peaks[top];
    Result result{noise != SILENT && peak - noise >= MIN_ABOVE_NOISE, this->frequency(top), peak, noise};
    if (!result.found)
      return result;
    // The receiver hears a remote on the steps around it as well, about as strong
    // while it is inside the filter: take the middle of them, not the first.
    const int edge = peak - 6;
    size_t low = top, high = top;
    while (low > 0 && peaks[low - 1] > edge)
      low--;
    while (high + 1 < peaks.size() && peaks[high + 1] > edge)
      high++;
    uint64_t weighted = 0, weights = 0;
    for (size_t i = low; i <= high; i++) {
      const uint64_t weight = peaks[i] - edge;
      weighted += weight * (i * static_cast<uint64_t>(this->step_));
      weights += weight;
    }
    const uint32_t offset = (weighted + weights / 2) / weights;
    result.frequency = (this->from_ + offset + 5000) / 10000 * 10000;
    return result;
  }

 protected:
  static constexpr int16_t SILENT = INT16_MIN;

  bool active_{false};
  uint32_t from_{0};
  uint32_t step_{1};
  size_t steps_{0};
  std::vector<int16_t> levels_;  // of every step in every sweep, the last one is now
  size_t at_{0};
  uint32_t sweeps_{0};
};

}  // namespace signal
}  // namespace tuya_rf
}  // namespace esphome
