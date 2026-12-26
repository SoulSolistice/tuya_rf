#pragma once
// The receive path of tuya_rf between the pin interrupt and the listeners, free
// of ESPHome includes and hardware access so it can be tested on the host
// (tests/test_receive.cpp, tests/bench).
//
//   pin edges -> EdgeRecorder (interrupt) -> timings -> CodeDecoder (loop) -> code
//
// Without a carrier the CMT2300A outputs demodulated noise: random edges, all the
// time. Three things tell a remote from that noise, and each has its place here:
//   - EdgeRecorder drops spikes and closes the hole they leave, so a spike inside
//     a pulse does not split it.
//   - is_code() looks at the shape: a code uses a few pulse widths over and over,
//     noise uses all of them.
//   - CodeDecoder uses every repeat of a press, not only the last one: two that
//     agree confirm the code, and their average removes the jitter.
//
// Timings are remote_base's: positive = mark (carrier on), negative = space.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <utility>
#include <vector>

namespace esphome {
namespace tuya_rf {
namespace receive {

/// Turns pin edges into timings in a ring buffer. edge() runs in the interrupt,
/// everything else in loop(); settle() and reset() need the interrupt held off.
class EdgeRecorder {
 public:
  void set_buffer(int32_t *buffer, uint32_t size) {
    this->buffer_ = buffer;
    this->size_ = size;
  }
  void set_filter_us(uint32_t filter_us) { this->filter_us_ = filter_us; }

  /// Forgets everything recorded so far. `carrier` is the pin's level now.
  void reset(uint32_t now, bool carrier) {
    this->read_at_ = this->write_at_;
    this->lost_ = false;
    this->partial_ = true;
    this->level_ = this->run_level_ = carrier;
    this->since_ = this->run_start_ = now;
  }

  /// Interrupt: the pin changed and is at `carrier` now.
  __attribute__((always_inline)) void edge(uint32_t now, bool carrier) {
    if (carrier == this->level_)
      return;  // a spike that was over before the interrupt ran
    this->confirm_(now);
    this->level_ = carrier;
    this->since_ = now;
  }

  /// Loop, interrupt held off: catches up with what no further edge has confirmed.
  /// Returns the pulse in progress as a timing (its length so far).
  int32_t settle(uint32_t now, bool carrier) {
    this->edge(now, carrier);
    this->confirm_(now);
    return timing_(this->run_level_, now - this->run_start_);
  }

  /// Loop: the next recorded timing; 0 stands for timings lost to a full buffer.
  bool pop(int32_t &timing) {
    if (this->read_at_ == this->write_at_)
      return false;
    timing = this->buffer_[this->read_at_];
    this->read_at_ = this->next_(this->read_at_);
    return true;
  }

 protected:
  static __attribute__((always_inline)) int32_t timing_(bool carrier, uint32_t us) {
    const int32_t length = us < 0x3FFFFFFFu ? static_cast<int32_t>(us) : 0x3FFFFFFF;
    return carrier ? length : -length;
  }
  __attribute__((always_inline)) uint32_t next_(uint32_t at) const { return at + 1 < this->size_ ? at + 1 : 0; }

  // The level held since since_ is real once it has outlasted the filter; only
  // then is the run before it over. A shorter one is a spike: the run goes on
  // through it. (ESPHome's remote_receiver confirms edges the same way.)
  __attribute__((always_inline)) void confirm_(uint32_t now) {
    if (this->level_ == this->run_level_ || now - this->since_ < this->filter_us_)
      return;
    if (this->partial_) {
      this->partial_ = false;  // recording began in the middle of this run
    } else {
      this->store_(timing_(this->run_level_, this->since_ - this->run_start_));
    }
    this->run_level_ = this->level_;
    this->run_start_ = this->since_;
  }

  __attribute__((always_inline)) void store_(int32_t timing) {
    uint32_t at = this->write_at_;
    uint32_t next = this->next_(at);
    if (this->lost_ && next != this->read_at_ && this->next_(next) != this->read_at_) {
      this->buffer_[at] = 0;
      at = next;
      next = this->next_(at);
      this->lost_ = false;
    }
    if (this->lost_ || next == this->read_at_) {
      this->lost_ = true;
      return;
    }
    this->buffer_[at] = timing;
    this->write_at_ = next;  // last: loop() reads up to here
  }

  volatile int32_t *buffer_{nullptr};
  uint32_t size_{0};
  uint32_t filter_us_{50};
  volatile uint32_t write_at_{0};
  volatile uint32_t read_at_{0};
  uint32_t since_{0};      // the last edge
  uint32_t run_start_{0};  // start of the pulse that spikes do not interrupt
  bool level_{false};
  bool run_level_{false};
  bool partial_{true};
  bool lost_{false};
};

/// Whether two widths are the same symbol, up to receive jitter.
inline bool same_width(int32_t a, int32_t b) {
  a = a < 0 ? -a : a;
  b = b < 0 ? -b : b;
  const int32_t diff = a > b ? a - b : b - a;
  return diff <= 60 + (a > b ? a : b) / 5;
}

/// Whether two gaps are the same one of a remote. Its timer keeps them closer than the
/// pulses need to be, and a dropout must not pass for one.
inline bool same_gap(int32_t a, int32_t b) {
  const int32_t diff = a > b ? a - b : b - a;
  return diff <= 200 - std::min(a, b) / 32;  // both are negative
}

/// A group of similar pulse widths, as rtl_433's pulse analyzer bins them.
struct WidthBin {
  int32_t low;
  int32_t high;
  int64_t sum;
  uint32_t count;
  int32_t mean() const { return static_cast<int32_t>((this->sum + this->count / 2) / this->count); }
};

/// Groups `widths` (sorted in place). A group spans at most 120 us plus a quarter of
/// its shortest member: more than receive jitter, less than the step between two
/// symbols.
inline std::vector<WidthBin> bin_widths(std::vector<int32_t> &widths) {
  std::vector<WidthBin> bins;
  std::sort(widths.begin(), widths.end());
  for (int32_t width : widths) {
    if (bins.empty() || width > bins.back().low + 120 + bins.back().low / 4) {
      bins.push_back({width, width, width, 1});
    } else {
      bins.back().high = width;
      bins.back().sum += width;
      bins.back().count++;
    }
  }
  return bins;
}

/// The widths of the marks or of the spaces of a frame, its start gap left out.
inline std::vector<int32_t> widths_of(const std::vector<int32_t> &frame, bool marks) {
  std::vector<int32_t> widths;
  widths.reserve(frame.size() / 2 + 1);
  for (size_t i = 1; i < frame.size(); i++) {
    if ((frame[i] > 0) == marks)
      widths.push_back(marks ? frame[i] : -frame[i]);
  }
  return widths;
}

/// Fewest marks of a code. Below that two frames of noise can be equal by chance.
static constexpr size_t MIN_MARKS = 7;
/// Fewest marks of a code that came only once: what rtl_433 asks of any package.
/// Noise makes shorter frames that look like a code many times an hour.
static constexpr size_t MIN_MARKS_ALONE = 16;
/// Fewest marks of a frame that is compared with the end of a longer one. There are
/// more ways to match by chance than between two frames of one length.
static constexpr size_t MIN_MARKS_TAIL = 12;

/// How many of `widths` lie outside the two commonest widths.
inline size_t count_odd(std::vector<int32_t> widths) {
  size_t first = 0, second = 0;
  for (const WidthBin &bin : bin_widths(widths)) {
    if (bin.count > first) {
      second = first;
      first = bin.count;
    } else if (bin.count > second) {
      second = bin.count;
    }
  }
  return widths.size() - first - second;
}

/// Whether a frame (start gap, mark, space, ..., mark) has the shape of a code:
/// at least nine in ten of its marks have one of two widths, and so do its spaces.
/// The rest is for a preamble or a stop bit.
inline bool is_code(const std::vector<int32_t> &frame) {
  if (frame.size() < 2 * MIN_MARKS)
    return false;  // without allocating: most of the noise ends here
  const std::vector<int32_t> marks = widths_of(frame, true), spaces = widths_of(frame, false);
  return marks.size() >= MIN_MARKS && count_odd(marks) * 10 <= marks.size() && count_odd(spaces) * 10 <= spaces.size();
}

/// The same for a frame no repeat confirms: it is longer, and only its first mark
/// and space (a preamble) may be odd. A pulse lost to noise leaves an odd one. A steady
/// tone, one width on and one off, holds no data; rtl_433 skips it as well.
inline bool is_flawless_code(const std::vector<int32_t> &frame) {
  std::vector<int32_t> marks = widths_of(frame, true), spaces = widths_of(frame, false);
  if (marks.size() < MIN_MARKS_ALONE)
    return false;
  marks.erase(marks.begin());
  spaces.erase(spaces.begin());
  if (count_odd(marks) != 0 || count_odd(spaces) != 0)
    return false;
  return bin_widths(marks).size() > 1 || bin_widths(spaces).size() > 1;
}

/// Whether a frame holds whole bytes and the mark that ends the last bit, and starts with a
/// bit like the others. One cut off somewhere, or with noise in front, seldom does.
inline bool is_whole_bytes(const std::vector<int32_t> &frame) {
  if (frame.size() < 2 * MIN_MARKS_ALONE || frame.size() % 2 != 0 || (frame.size() / 2 - 1) % 8 != 0)
    return false;
  for (size_t first : {1, 2}) {
    bool like_another = false;
    for (size_t i = first + 2; i < frame.size() && !like_another; i += 2)
      like_another = same_width(frame[first], frame[i]);
    if (!like_another)
      return false;
  }
  return true;
}

/// Replaces every width by the mean of its group, marks and spaces apart: the jitter
/// is averaged out over all pulses of the same width, and what is left is what the
/// remote's own timer meant. A group is split where a large step in it has several
/// pulses on both sides: two widths a remote keeps apart on purpose.
inline void group_widths(std::vector<int32_t> &frame) {
  static constexpr size_t SEVERAL = 3;
  for (bool marks : {true, false}) {
    std::vector<int32_t> widths = widths_of(frame, marks);
    std::vector<WidthBin> bins = bin_widths(widths);
    // A stray or two just past the end of a group belong to it (rtl_433 fuses bins
    // whose means are close).
    for (size_t i = 0; i + 1 < bins.size();) {
      if (std::min(bins[i].count, bins[i + 1].count) < SEVERAL && same_width(bins[i].mean(), bins[i + 1].mean())) {
        bins[i].high = bins[i + 1].high;
        bins[i].sum += bins[i + 1].sum;
        bins[i].count += bins[i + 1].count;
        bins.erase(bins.begin() + i + 1);
      } else {
        i++;
      }
    }
    size_t begin = 0;
    for (size_t i = 0; i < bins.size(); i++) {
      const size_t end = begin + bins[i].count;
      size_t split = 0;
      // Jitter leaves small steps all over a group, two widths one large step.
      int32_t widest = std::max(20 + bins[i].low / 20, (bins[i].high - bins[i].low) * 2 / 5);
      for (size_t k = begin + SEVERAL; k + SEVERAL <= end; k++) {
        if (widths[k] - widths[k - 1] > widest) {
          widest = widths[k] - widths[k - 1];
          split = k;
        }
      }
      if (split != 0) {
        WidthBin low{widths[begin], widths[split - 1], 0, static_cast<uint32_t>(split - begin)};
        for (size_t k = begin; k < split; k++)
          low.sum += widths[k];
        bins[i] = {widths[split], bins[i].high, bins[i].sum - low.sum, static_cast<uint32_t>(end - split)};
        bins.insert(bins.begin() + i, low);
      }
      begin += bins[i].count;
    }
    for (size_t i = 1; i < frame.size(); i++) {
      if ((frame[i] > 0) != marks)
        continue;
      const int32_t width = marks ? frame[i] : -frame[i];
      for (const WidthBin &bin : bins) {
        if (width <= bin.high) {
          frame[i] = marks ? bin.mean() : -bin.mean();
          break;
        }
      }
    }
  }
}

/// The CMT2300A makes marks shorter and spaces longer, by 10 to 40 us each and more for
/// a weak signal: 400 and 1200 us came as 369 and 1166, the spaces as 435 and 1230.
/// Where a remote has the same two widths in marks and in spaces the truth is half way.
/// Takes a code with its gap in front whose widths group_widths() has averaged.
inline void even_out(std::vector<int32_t> &code) {
  std::vector<int32_t> widths[2];  // of marks, of spaces
  for (size_t i = 1; i < code.size(); i++) {
    std::vector<int32_t> &known = widths[code[i] < 0];
    const int32_t width = std::abs(code[i]);
    if (std::find(known.begin(), known.end(), width) == known.end())
      known.push_back(width);
  }
  auto nearest = [](const std::vector<int32_t> &known, int32_t width) {
    return *std::min_element(known.begin(), known.end(),
                             [width](int32_t a, int32_t b) { return std::abs(a - width) < std::abs(b - width); });
  };
  if (widths[0].empty() || widths[1].empty())
    return;
  int32_t sum = 0, pairs = 0, low = INT32_MAX, high = INT32_MIN;
  for (int32_t mark : widths[0]) {
    const int32_t space = nearest(widths[1], mark), longer = space - mark;
    if (nearest(widths[0], space) != mark || !same_width(mark, space))
      continue;
    sum += longer;
    pairs++;
    low = std::min(low, longer);
    high = std::max(high, longer);
  }
  // The chip does the same to all of them. Anything else is the remote's own.
  if (pairs < 2 || high - low > 50)
    return;
  const int32_t shift = sum / pairs / 2;
  for (int32_t &timing : code)
    timing += shift;  // marks are positive, spaces negative
}

struct DecoderSettings {
  uint32_t start_min_us{6000};   // a gap this long ends a frame...
  uint32_t start_max_us{49999};  // ...and one up to here also starts the next
  uint32_t end_us{50000};        // a gap this long ends the press; the next one starts after it
  uint32_t max_timings{500};     // longer frames are noise
  uint32_t min_repeats{1};       // equal frames needed; 1 also takes a lone frame that is whole
};

/// Splits timings into frames and decides which of them are a code.
class CodeDecoder {
 public:
  DecoderSettings settings;

  /// Forgets the frame in progress and the press it belongs to.
  void reset() {
    this->in_frame_ = false;
    this->wait_for_gap_ = false;
    this->before_.clear();
    this->candidates_.clear();
    this->doubt_ = false;
    this->quiet_us_ = 0;
  }

  /// Forgets the frame in progress, not the press: the receiver was away for a moment,
  /// as during a send. A code already delivered is not a new one afterwards.
  void pause() {
    this->in_frame_ = false;
    this->wait_for_gap_ = false;
    this->before_.clear();
    this->candidates_.erase(std::remove_if(this->candidates_.begin(), this->candidates_.end(),
                                           [](const Candidate &c) { return !c.delivered; }),
                            this->candidates_.end());
    this->quiet_us_ = 0;
  }

  /// Takes the next timing. True when it completed a code, which is in code().
  bool feed(int32_t timing) {
    const uint32_t length = timing < 0 ? -static_cast<uint32_t>(timing) : timing;
    bool complete = !this->candidates_.empty() && this->age_(length);
    if (timing < 0 && length >= this->settings.start_min_us) {
      this->wait_for_gap_ = false;
      complete = this->close_frame_(timing) || complete;
      const bool ends = length >= this->settings.end_us;
      if (ends)
        complete = this->end_press_(length) || complete;
      if (ends || length < this->settings.start_max_us) {
        // The silence before a press is not the remote's own gap.
        this->begin_frame_(ends ? -LONGEST_US : timing, ends);
      }
    } else if (this->in_frame_) {
      // Lost timings (0), a carrier that stays on, or more pulses than any code has.
      const bool alternates = (timing > 0) == (this->frame_.back() < 0);
      if (timing == 0 || !alternates || length >= static_cast<uint32_t>(LONGEST_US) ||
          this->frame_.size() >= this->settings.max_timings) {
        this->in_frame_ = false;
        this->before_.clear();
        // Whatever follows a pulse that is too long, or too many, is no beginning. It may
        // be the end of a frame: a strong remote can start as one long pulse.
        this->wait_for_gap_ = timing != 0 && alternates;
        if (this->wait_for_gap_)
          this->wait_(timing);
      } else {
        this->frame_.push_back(timing);
      }
    } else if (timing > 0 && length < static_cast<uint32_t>(LONGEST_US) && !this->wait_for_gap_) {
      // In the middle of something, as after a reset. Its end may still be of use.
      this->begin_frame_(-LONGEST_US, true);
      this->frame_.push_back(timing);
    } else if (this->wait_for_gap_) {
      this->wait_(timing);
    }
    return complete;
  }

  /// Takes the length so far of the pulse in progress, so that a press ends without
  /// waiting for an edge that may never come. True as for feed().
  bool idle(int32_t running) {
    const uint32_t length = running < 0 ? -static_cast<uint32_t>(running) : running;
    bool complete = false;
    if (running < 0 && length >= this->settings.end_us) {
      complete = this->close_frame_(running);
      complete = this->end_press_(length) || complete;
    } else if (this->in_press() && this->hold_over_(this->quiet_us_ + length)) {
      complete = this->end_press_();
    }
    return complete;
  }

  /// Whether something strong is on the air. While it is, a press with no good frame is
  /// more likely disturbed by another sender than over: after a release it is silent.
  void set_loud(bool loud) { this->loud_ = loud; }

  /// Whether the press in progress is far above the noise. Then one flawless frame with
  /// nothing after it is enough: the radio often gives noise for the first frame or two,
  /// and a short press has no other.
  void set_strong(bool strong) { this->strong_ = strong; }

  bool in_frame() const { return this->in_frame_; }
  /// Whether a frame that looked like a code came lately: a press may be going on.
  bool in_press() const { return !this->candidates_.empty(); }
  /// Counts the frames begun, so a caller can tell a new one from the last.
  uint32_t frames() const { return this->frames_; }
  /// The last completed code: the start gap, the data, the synthetic end gap.
  const std::vector<int32_t> &code() const { return this->code_; }
  /// Why a press with a code ended, for the log: the silence that ended it, or 0 when no
  /// good frame came for `quiet_us`.
  struct End {
    uint32_t frames, silence_us, quiet_us;
    bool loud;
  };
  /// Of the press that ended since the last call. False if none did.
  bool take_end(End &end) {
    end = this->end_;
    this->end_.frames = 0;
    return end.frames != 0;
  }
  /// A press ended without a code though a frame of it looked like one: that frame and the
  /// one before, empty if there is nothing new.
  void take_missed(std::vector<int32_t> &before, std::vector<int32_t> &frame) {
    before.clear();
    frame.clear();
    std::swap(before, this->missed_before_);
    std::swap(frame, this->missed_);
  }
  /// How many equal frames it was built from.
  uint32_t repeats() const { return this->repeats_; }

 protected:
  struct Candidate {
    std::vector<int32_t> sum;
    std::vector<int32_t> shape;  // the first frame, its widths grouped
    uint32_t count;              // frames in the sum
    uint32_t tails;              // 1 when the first frame of the press ended in the same pulses
    uint32_t duration_us;
    bool delivered;
    bool whole;  // stood between two of the remote's own gaps, so neither end is cut off
    bool last;   // stood between the remote's own gap and a longer silence, in whole bytes
    uint32_t votes() const { return this->count + this->tails; }
    int32_t mean(size_t i) const { return this->sum[i] / static_cast<int32_t>(this->count); }
  };
  static constexpr size_t MAX_CANDIDATES = 3;
  static constexpr int32_t LONGEST_US = 20000;  // no pulse of a remote is longer
  static constexpr uint32_t MAX_AVERAGED = 16;
  static constexpr uint32_t HOLD_FRAMES = 3;
  static constexpr uint32_t LOUD_HOLD_US = 1500000;  // weather sensors send for 0.6 s
  static constexpr uint32_t VOTES_FOR_ANOTHER = 3;

  // Noise can fill the silence after a press, so that no gap of end_us ends it. Then
  // it is over when no frame has come for this long: enough to miss two repeats in
  // between, and short enough to tell two quick taps apart.
  uint32_t hold_us_() const {
    uint32_t longest = 0;
    for (const Candidate &c : this->candidates_)
      longest = std::max(longest, c.duration_us);
    return HOLD_FRAMES * longest + longest / 2;
  }

  bool hold_over_(uint32_t quiet_us) const {
    return quiet_us >= this->hold_us_() && (!this->loud_ || quiet_us >= LOUD_HOLD_US);
  }

  // Lets time pass. True when that ended the press and delivered a lone frame.
  bool age_(uint32_t length) {
    this->quiet_us_ += std::min<uint32_t>(length, 0x3FFFFFFF);
    return this->hold_over_(this->quiet_us_) && this->end_press_();
  }

  // The next frame is a new press. True when a lone frame was delivered.
  bool end_press_(uint32_t silence_us = 0) {
    const bool complete = this->deliver_lone_();
    for (const Candidate &c : this->candidates_) {
      if (c.delivered)
        this->end_ = {c.count, silence_us, this->quiet_us_, this->loud_};
    }
    if (!complete && !this->candidates_.empty() &&
        std::none_of(this->candidates_.begin(), this->candidates_.end(),
                     [](const Candidate &c) { return c.delivered; })) {
      this->missed_ = this->candidates_.back().sum;
      this->missed_before_ = this->frame_;  // close_frame_() left it there
    }
    this->candidates_.clear();
    this->before_.clear();
    this->doubt_ = false;
    return complete;
  }

  // Keeps what comes after the last pulse that was too long, to compare the next frame with.
  void wait_(int32_t timing) {
    if (timing == 0 || timing >= LONGEST_US || this->before_.size() >= this->settings.max_timings)
      this->before_.clear();
    this->before_.push_back(timing);
    this->before_voted_ = false;
  }

  void begin_frame_(int32_t gap, bool start_unknown) {
    this->frame_.assign(1, gap);
    this->in_frame_ = true;
    this->start_unknown_ = start_unknown;
    this->frames_++;
  }

  // `gap` ends the frame in progress.
  bool close_frame_(int32_t gap) {
    if (!this->in_frame_)
      return false;
    this->in_frame_ = false;
    const bool complete = this->frame_.size() >= 2 * MIN_MARKS && this->judge_frame_(gap);
    std::swap(this->before_, this->frame_);
    return complete;
  }

  bool judge_frame_(int32_t gap) {
    // Noise hides where the first frame of a press starts, not where it ends: the
    // second one is a repeat when the frame before it ends in the same pulses.
    const bool repeats_tail = this->repeats_tail_();
    // What does not look like a code is noise, or a code with more widths than most.
    // Whether it repeats tells: noise does not.
    this->before_voted_ = is_code(this->frame_) || repeats_tail;
    if (!this->before_voted_)
      return false;
    Candidate &c = this->vote_();
    if (repeats_tail)
      c.tails = 1;
    c.whole |= !this->start_unknown_ && same_gap(this->frame_[0], gap);
    c.last |=
        !this->start_unknown_ && gap < this->frame_[0] && is_whole_bytes(this->frame_) && !this->ends_otherwise_();
    this->quiet_us_ = 0;
    if (c.delivered) {
      this->forget_damaged_();
      return false;
    }
    if (c.votes() < this->votes_needed_())
      return false;
    this->deliver_(c);
    return true;
  }

  // Whether the frame before this one ends in the same pulses. Its first mark may have
  // run into the noise before it and is not compared.
  bool repeats_tail_() const {
    const size_t size = this->frame_.size(), before = this->before_.size();
    if (before < size || (before == size && this->before_voted_))
      return false;  // of the same length and voted for: counted already
    if (before > size && size < 2 * MIN_MARKS_TAIL)
      return false;
    std::vector<int32_t> tail(this->before_.end() - size, this->before_.end());
    if (!matches_(tail, this->frame_, 2)) {
      std::vector<int32_t> shape = this->frame_;
      group_widths(tail);
      group_widths(shape);
      if (!matches_(tail, shape, 2))
        return false;
    }
    // A frame that was cut off matches the tail of a whole one as well when its bits
    // are regular. Then the whole one goes on in front of the tail: with pulses of the
    // code, not with noise. One bit in front is enough to doubt a frame that repeats
    // itself. For any other the whole one is at least four bits longer, or the part
    // would repeat itself too.
    const size_t enough = is_regular_(this->frame_) ? 2 : 8;
    size_t like_code = 0, looked_at = 0;
    for (size_t i = before - size; i > 0 && looked_at < enough; i--, looked_at++) {
      for (size_t k = 2; k < size; k++) {
        if ((this->frame_[k] > 0) == (this->before_[i] > 0) && same_width(this->frame_[k], this->before_[i])) {
          like_code++;
          break;
        }
      }
    }
    return looked_at == 0 || like_code < looked_at;
  }

  // Whether the end of the frame before this one came through and differs: then one of the
  // two was cut off. After noise there is nothing to compare.
  bool ends_otherwise_() const {
    static constexpr size_t ENOUGH = 8, BY_CHANCE = 2;  // noise can look like a pulse or two
    if (this->before_.size() <= ENOUGH)
      return false;
    const size_t most = std::min(this->before_.size(), this->frame_.size()) - 1;
    size_t alike = 0, clean = 0;
    for (bool same = true; clean < most; clean++) {
      const int32_t was = this->before_[this->before_.size() - 1 - clean];
      const auto like_was = [was](int32_t pulse) { return (pulse > 0) == (was > 0) && same_width(pulse, was); };
      if (std::none_of(this->frame_.begin() + 1, this->frame_.end(), like_was))
        break;
      same = same && like_was(this->frame_[this->frame_.size() - 1 - clean]);
      alike += same;
    }
    return clean >= ENOUGH && alike + BY_CHANCE < clean;
  }

  // Whether a frame repeats itself: its pulses match those some bits further on.
  static bool is_regular_(const std::vector<int32_t> &frame) {
    for (size_t shift = 2; shift <= frame.size() / 2; shift += 2) {
      size_t i = 1;
      while (i + shift < frame.size() && same_width(frame[i], frame[i + shift]))
        i++;
      if (i + shift == frame.size())
        return true;
    }
    return false;
  }

  // Equal frames that make a code. After the first code of a press another one is
  // more likely the same, damaged twice in the same place, than one the remote sends
  // when it is released.
  uint32_t votes_needed_() const {
    uint32_t needed = 2;
    for (const Candidate &c : this->candidates_) {
      if (c.delivered)
        needed = VOTES_FOR_ANOTHER;
    }
    return std::max(needed, this->settings.min_repeats);
  }

  // A frame with an odd pulse in it that came between two of the code was the same
  // code, damaged. A clean one may be another code the remote sends in turn.
  void forget_damaged_() {
    this->candidates_.erase(std::remove_if(this->candidates_.begin(), this->candidates_.end(),
                                           [](const Candidate &c) { return !c.delivered && !is_flawless_code(c.sum); }),
                            this->candidates_.end());
  }

  // Compares the widths by their group: jitter that would hide a repeat does not
  // move a pulse from one group to another. The start gap (0) is not part of the
  // code, noise can cut it short.
  static bool matches_(const std::vector<int32_t> &a, const std::vector<int32_t> &b, size_t from = 1) {
    if (a.size() != b.size())
      return false;
    for (size_t i = from; i < a.size(); i++) {
      if (!same_width(a[i], b[i]))
        return false;
    }
    return true;
  }

  // Adds the frame to the candidate it repeats, or makes it a new one.
  Candidate &vote_() {
    uint32_t duration = 0;
    for (int32_t timing : this->frame_)
      duration += timing < 0 ? -timing : timing;
    std::vector<int32_t> shape = this->frame_;
    group_widths(shape);
    for (Candidate &c : this->candidates_) {
      if (!matches_(c.shape, shape))
        continue;
      if (!same_width(c.mean(0), this->frame_[0]))
        c.sum[0] = this->frame_[0] * static_cast<int32_t>(c.count);
      if (c.count < MAX_AVERAGED) {
        for (size_t i = 0; i < c.sum.size(); i++)
          c.sum[i] += this->frame_[i];
        c.count++;
      }
      return c;
    }
    if (this->candidates_.size() >= MAX_CANDIDATES) {
      // Drop the least repeated one. A delivered one came at least twice.
      auto worst = std::min_element(this->candidates_.begin(), this->candidates_.end(),
                                    [](const Candidate &a, const Candidate &b) { return a.votes() < b.votes(); });
      this->doubt_ |= worst->whole;
      this->candidates_.erase(worst);
    }
    this->candidates_.push_back({this->frame_, std::move(shape), 1, 0, duration, false, false, false});
    return this->candidates_.back();
  }

  // The press ended without two equal frames. A single one is taken if lone frames are
  // allowed and there is no doubt about it: it is flawless, whole, and the only such
  // one. A button released in the middle of a frame leaves a part that looks like a
  // code; no code is better than that. With a strong signal the last frame of a press will
  // do, if nothing else in the press was flawless.
  bool deliver_lone_() {
    if (this->settings.min_repeats > 1 || this->doubt_)
      return false;
    Candidate *lone = nullptr, *last = nullptr;
    size_t flawless = 0;
    for (Candidate &c : this->candidates_) {
      if (c.delivered)
        return false;
      if (!is_flawless_code(c.sum))
        continue;
      flawless++;
      if (c.last)
        last = &c;
      if (!c.whole)
        continue;
      if (lone != nullptr)
        return false;
      lone = &c;
    }
    if (lone == nullptr && this->strong_ && flawless == 1)
      lone = last;
    if (lone == nullptr)
      return false;
    this->deliver_(*lone);
    return true;
  }

  void deliver_(Candidate &c) {
    c.delivered = true;
    this->repeats_ = c.votes();
    this->code_.clear();
    this->code_.reserve(c.sum.size() + 1);
    for (size_t i = 0; i < c.sum.size(); i++)
      this->code_.push_back(c.mean(i));
    if (is_code(this->code_)) {
      group_widths(this->code_);
      even_out(this->code_);
    }
    this->code_.push_back(-static_cast<int32_t>(this->settings.end_us));
  }

  bool in_frame_{false};
  bool loud_{false};
  bool strong_{false};
  std::vector<int32_t> missed_, missed_before_;
  End end_{};
  bool wait_for_gap_{false};   // nothing before the next gap can be a frame
  bool start_unknown_{false};  // no gap of the remote before it
  std::vector<int32_t> frame_;
  std::vector<int32_t> before_;  // the frame that ended where this one began
  bool before_voted_{false};     // whether it counted as a code
  std::vector<Candidate> candidates_;
  bool doubt_{false};  // a whole frame had to make room for others
  uint32_t quiet_us_{0};
  std::vector<int32_t> code_;
  uint32_t frames_{0};
  uint32_t repeats_{0};
};

}  // namespace receive
}  // namespace tuya_rf
}  // namespace esphome
