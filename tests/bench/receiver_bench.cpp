// Compares the receive path of tuya_rf with the one it replaces, on the same
// edges. Run it with tests/bench/run.sh.
//
//   (no argument)      presses of a remote at falling signal levels, then noise alone
//   --demo             what both log in one minute of noise with one press
//   --held N           presses of 4 s, min_repeats N
//   --model            how close the modelled noise is to the real one
//   --play FILE...     recordings (.cu8, 250 kS/s, as in rtl_433_tests), noise added
//
// The signal levels are those of radio_model.h, a model. Differences between the
// two columns mean something, the absolute numbers do not carry over to a room.

#include "old_receiver.h"
#include "radio_model.h"
#include "real_noise.h"
#include "tuya_rf_receive.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

using namespace esphome::tuya_rf::receive;
using radio_model::Demodulator;
using radio_model::Random;

using Timings = std::vector<int32_t>;

// Both receivers behind the same pin, loop() called every millisecond.
class Receivers {
 public:
  static uint32_t min_repeats;
  old_receiver::Receiver before;
  EdgeRecorder recorder;
  CodeDecoder decoder;
  std::vector<Timings> before_codes, after_codes;
  std::vector<uint32_t> before_at, after_at;

  // The old defaults (6 to 10 ms) hear no remote with another frame gap; `tuned`
  // gives the old receiver the limits of the new one, as an owner would by hand.
  explicit Receivers(bool tuned) : ring_(1000) {
    if (tuned) {
      this->before.start_pulse_min_us_ = this->decoder.settings.start_min_us;
      this->before.start_pulse_max_us_ = this->decoder.settings.start_max_us;
    }
    this->decoder.settings.min_repeats = min_repeats;
    this->recorder.set_buffer(this->ring_.data(), this->ring_.size());
    this->before.start(false);
    this->recorder.reset(0, false);
  }

  void run(uint32_t us, bool carrier) {
    // `carrier` lasts for `us` from now on.
    if (carrier != this->pin_) {
      this->pin_ = carrier;
      this->before.edge(this->now_, carrier);
      this->recorder.edge(this->now_, carrier);
    }
    const uint32_t end = this->now_ + us;
    while (end - this->now_ > this->next_loop_ - this->now_ || end == this->next_loop_) {
      this->now_ = this->next_loop_;
      this->next_loop_ += 1000;
      this->loop_();
      if (this->now_ == end)
        return;
    }
    this->now_ = end;
  }
  uint32_t now() const { return this->now_; }

 protected:
  void loop_() {
    if (this->before.loop()) {
      this->before_codes.push_back(this->before.temp_);
      this->before_at.push_back(this->now_);
    }
    const int32_t running = this->recorder.settle(this->now_, this->pin_);
    int32_t timing;
    while (this->recorder.pop(timing)) {
      if (this->decoder.feed(timing))
        this->take_();
    }
    if (this->decoder.idle(running))
      this->take_();
  }
  void take_() {
    this->after_codes.push_back(this->decoder.code());
    this->after_at.push_back(this->now_);
  }

  std::vector<int32_t> ring_;
  uint32_t now_{0};
  uint32_t next_loop_{1000};
  bool pin_{false};
};

uint32_t Receivers::min_repeats = 1;

struct Remote {
  const char *name;
  uint32_t gap_us;    // between frames
  uint32_t short_us;  // a zero is short on, long off; a one the reverse
  uint32_t long_us;
  uint32_t bits;
  uint32_t repeats;
  bool stop_bit;  // a last short mark before the gap
  bool tuned;     // the old receiver needs its gap limits set for it
};

// The fan remote of tuya.yaml, which the old defaults were made for, and an EV1527.
static const Remote FAN{"ceiling fan remote (tuya.yaml), 6.0 ms gap", 6042, 380, 1105, 33, 7, false, false};
static const Remote EV1527{
    "EV1527 remote, 10.9 ms gap (old gap limits set by hand)", 10850, 350, 1050, 24, 7, true, true};

static const Remote SHORT_PULSES{"a remote with pulses of 250 us, 10 ms gap", 10000, 250, 1250, 33, 7, true, true};
static const Remote LONG{"a remote with 66 bits, 8 ms gap", 8000, 400, 800, 66, 7, true, false};

static Timings random_code(const Remote &remote, Random &random) {
  Timings code;
  for (uint32_t i = 0; i < remote.bits; i++) {
    const bool one = random.next() & 0x100;
    code.push_back(one ? remote.long_us : remote.short_us);
    code.push_back(-static_cast<int32_t>(one ? remote.short_us : remote.long_us));
  }
  if (remote.stop_bit) {
    code.push_back(remote.short_us);
  } else {
    code.pop_back();
  }
  return code;
}

// Whether a delivered code (start gap, data, end gap) is `sent`, by remote_base's
// default tolerance of 25 %. Adds the timing error to `error`.
static bool is_sent(const Timings &got, const Timings &sent, double &error) {
  if (got.size() != sent.size() + 2)
    return false;
  double sum = 0;
  for (size_t i = 0; i < sent.size(); i++) {
    const double off = got[i + 1] - sent[i];
    if ((got[i + 1] > 0) != (sent[i] > 0) || std::abs(off) > 0.25 * std::abs(sent[i]))
      return false;
    sum += std::abs(off);
  }
  error += sum / sent.size();
  return true;
}

struct Tally {
  uint32_t presses{0};
  uint32_t received{0};  // presses whose code came through
  uint32_t extra{0};     // deliveries beyond one for each press
  uint32_t wrong{0};     // codes nobody sent
  double error{0};
  double delay_ms{0};
  void add(const std::vector<Timings> &codes, const std::vector<uint32_t> &at, const Timings &sent, uint32_t start) {
    uint32_t good = 0;
    for (size_t i = 0; i < codes.size(); i++) {
      double off = 0;
      if (!is_sent(codes[i], sent, off)) {
        this->wrong++;
      } else if (good++ == 0) {
        this->error += off;
        this->delay_ms += (at[i] - start) / 1000.0;
      }
    }
    this->presses++;
    this->received += good > 0;
    this->extra += good > 1 ? good - 1 : 0;
  }
  void add(const Tally &other) {
    this->presses += other.presses;
    this->received += other.received;
    this->extra += other.extra;
    this->wrong += other.wrong;
    this->error += other.error;
    this->delay_ms += other.delay_ms;
  }
};

static void transmit(Receivers &receivers, Demodulator &radio, Random &random, uint32_t us, float amplitude) {
  for (uint32_t t = 0; t < us; t += Demodulator::STEP_US) {
    float a, b;
    random.normal(a, b);
    a = a * 0.70711f + amplitude;
    b *= 0.70711f;
    receivers.run(Demodulator::STEP_US, radio.step(std::hypot(a, b)));
  }
}

static void simulate_presses(const Remote &remote, float snr_db, uint32_t presses, uint32_t seed, Tally &before,
                             Tally &after) {
  const float amplitude = std::pow(10.0f, snr_db / 20.0f);
  Random random(seed);
  for (uint32_t i = 0; i < presses; i++) {
    const Timings sent = random_code(remote, random);
    Receivers receivers(remote.tuned);
    Demodulator radio;
    transmit(receivers, radio, random, 150000 + random.below(50000), 0);
    receivers.before_codes.clear();
    receivers.after_codes.clear();
    receivers.before_at.clear();
    receivers.after_at.clear();
    const uint32_t start = receivers.now();
    for (uint32_t r = 0; r < remote.repeats; r++) {
      for (int32_t timing : sent)
        transmit(receivers, radio, random, std::abs(timing), timing > 0 ? amplitude : 0);
      transmit(receivers, radio, random, remote.gap_us, 0);
    }
    transmit(receivers, radio, random, 400000, 0);
    before.add(receivers.before_codes, receivers.before_at, sent, start);
    after.add(receivers.after_codes, receivers.after_at, sent, start);
  }
}

static void press_table(Remote remote, const std::vector<float> &levels, uint32_t presses, uint32_t repeats = 0) {
  if (repeats != 0)
    remote.repeats = repeats;
  const uint32_t parts = 4;
  std::vector<Tally> before(levels.size() * parts), after(levels.size() * parts);
  std::vector<std::thread> threads;
  for (uint32_t part = 0; part < parts * 2; part++) {
    threads.emplace_back([&, part] {
      for (size_t job = part; job < before.size(); job += parts * 2)
        simulate_presses(remote, levels[job / parts], presses / parts, 1000 + job, before[job], after[job]);
    });
  }
  for (std::thread &thread : threads)
    thread.join();

  std::printf("\n%s, %u presses of %u frames per row\n", remote.name, presses, remote.repeats);
  std::printf("  signal   |      code received       | wrong codes  |  timing error   | after the press began\n");
  std::printf("over noise |   before        after    | before after | before    after | before    after\n");
  for (size_t i = 0; i < levels.size(); i++) {
    Tally b, a;
    for (uint32_t part = 0; part < parts; part++) {
      b.add(before[i * parts + part]);
      a.add(after[i * parts + part]);
    }
    char text[4][16];
    auto mean = [](char *out, double sum, uint32_t n, const char *unit) {
      if (n == 0) {
        std::snprintf(out, 16, "%s", "-");
      } else {
        std::snprintf(out, 16, "%.0f %s", sum / n, unit);
      }
    };
    mean(text[0], b.error, b.received, "us");
    mean(text[1], a.error, a.received, "us");
    mean(text[2], b.delay_ms, b.received, "ms");
    mean(text[3], a.delay_ms, a.received, "ms");
    std::printf("  %5.1f dB |  %5.1f %%      %5.1f %%    | %5u  %5u | %6s   %6s | %6s   %6s\n", levels[i],
                100.0 * b.received / b.presses, 100.0 * a.received / a.presses, b.wrong + b.extra, a.wrong + a.extra,
                text[0], text[1], text[2], text[3]);
  }
}

// Taps: the button is released anywhere between one and four frames, and the remote
// stops there and then. Counts what each receiver makes of it.
static void tap_table(const Remote &remote, const std::vector<float> &levels, uint32_t taps) {
  struct Count {
    uint32_t right{0}, wrong{0}, nothing{0};
    void add(const std::vector<Timings> &codes, const Timings &sent) {
      uint32_t good = 0;
      double error = 0;
      for (const Timings &code : codes)
        good += is_sent(code, sent, error);
      if (codes.empty()) {
        this->nothing++;
      } else if (good == codes.size()) {
        this->right++;
      } else {
        this->wrong++;
      }
    }
  };
  std::vector<Count> before(levels.size()), after(levels.size());
  std::vector<std::thread> threads;
  for (size_t level = 0; level < levels.size(); level++) {
    threads.emplace_back([&, level] {
      const float amplitude = std::pow(10.0f, levels[level] / 20.0f);
      Random random(500 + level);
      for (uint32_t i = 0; i < taps; i++) {
        const Timings sent = random_code(remote, random);
        Receivers receivers(remote.tuned);
        Demodulator radio;
        transmit(receivers, radio, random, 150000 + random.below(50000), 0);
        receivers.before_codes.clear();
        receivers.after_codes.clear();
        uint32_t frame = remote.gap_us;
        for (int32_t timing : sent)
          frame += std::abs(timing);
        uint32_t left = frame + random.below(3 * frame);
        while (left > 0) {
          for (size_t k = 0; k <= sent.size() && left > 0; k++) {
            const int32_t timing = k < sent.size() ? sent[k] : -static_cast<int32_t>(remote.gap_us);
            const uint32_t length = std::min<uint32_t>(left, std::abs(timing));
            transmit(receivers, radio, random, length, timing > 0 ? amplitude : 0);
            left -= length;
          }
        }
        transmit(receivers, radio, random, 400000, 0);
        before[level].add(receivers.before_codes, sent);
        after[level].add(receivers.after_codes, sent);
      }
    });
  }
  for (std::thread &thread : threads)
    thread.join();
  std::printf("\n%s, %u taps, released anywhere between one and four frames\n", remote.name, taps);
  std::printf("  signal   |          before            |           after\n");
  std::printf("over noise |  right    wrong   nothing  |  right    wrong   nothing\n");
  for (size_t level = 0; level < levels.size(); level++) {
    const Count &b = before[level], &a = after[level];
    std::printf("  %5.1f dB | %5.1f %%  %5.1f %%  %5.1f %%  | %5.1f %%  %5.1f %%  %5.1f %%\n", levels[level],
                100.0 * b.right / taps, 100.0 * b.wrong / taps, 100.0 * b.nothing / taps, 100.0 * a.right / taps,
                100.0 * a.wrong / taps, 100.0 * a.nothing / taps);
  }
}

static void print_codes(const char *who, const std::vector<Timings> &codes) {
  for (const Timings &code : codes) {
    std::printf("  %s:", who);
    for (size_t i = 0; i < code.size() && i < 24; i++)
      std::printf(" %d", code[i]);
    std::printf("%s (%zu)\n", code.size() > 24 ? " ..." : "", code.size());
  }
}

// Noise as captured from a module, its mark/space pairs drawn at random, with a
// silence of around 90 ms every few seconds: the dumps in the issue came every few
// seconds, and the old receiver logs only what a silence of 50 ms ends.
static void real_noise_hours(uint32_t hours, bool verbose) {
  std::vector<std::pair<int32_t, int32_t>> pairs;
  const size_t n = sizeof(REAL_NOISE) / sizeof(REAL_NOISE[0]);
  for (size_t i = 0; i + 1 < n; i++) {
    if (REAL_NOISE[i] > 0 && REAL_NOISE[i + 1] < 0)
      pairs.emplace_back(REAL_NOISE[i], -REAL_NOISE[i + 1]);
  }
  const uint32_t parts = 8;
  std::vector<uint32_t> before(parts), after(parts);
  std::vector<std::vector<Timings>> samples(parts);
  std::vector<std::thread> threads;
  for (uint32_t part = 0; part < parts; part++) {
    threads.emplace_back([&, part] {
      Random random(77 + part);
      Receivers receivers(false);
      uint64_t left = 3600000000ull * hours / parts;
      while (left > 0) {
        const auto &pair = pairs[random.below(pairs.size())];
        // A pulse of its own length each time, not one of 459.
        const uint32_t mark = pair.first * (0.9f + 0.2f * random.uniform());
        const uint32_t space = pair.second * (0.9f + 0.2f * random.uniform());
        const uint32_t silence = random.below(3000) == 0 ? 60000 + random.below(60000) : 0;
        receivers.run(mark, true);
        receivers.run(space + silence, false);
        left -= std::min<uint64_t>(left, mark + space + silence);
      }
      before[part] = receivers.before_codes.size();
      after[part] = receivers.after_codes.size();
      samples[part] = receivers.after_codes;
    });
  }
  for (std::thread &thread : threads)
    thread.join();
  uint32_t b = 0, a = 0;
  for (uint32_t part = 0; part < parts; part++) {
    b += before[part];
    a += after[part];
  }
  std::printf("  noise recorded from a module (issue 6), resampled, %u h:   before %u, after %u\n", hours, b, a);
  if (verbose) {
    for (const auto &codes : samples)
      print_codes("after", codes);
  }
}

static void model_noise_minutes(uint32_t minutes, bool verbose) {
  const uint32_t parts = 8;
  std::vector<uint32_t> before(parts), after(parts);
  std::vector<std::vector<Timings>> samples(parts);
  std::vector<std::thread> threads;
  for (uint32_t part = 0; part < parts; part++) {
    threads.emplace_back([&, part] {
      Random random(177 + part);
      Receivers receivers(false);
      Demodulator radio;
      for (uint32_t second = 0; second < minutes * 60 / parts; second++)
        transmit(receivers, radio, random, 1000000, 0);
      before[part] = receivers.before_codes.size();
      after[part] = receivers.after_codes.size();
      samples[part] = receivers.after_codes;
    });
  }
  for (std::thread &thread : threads)
    thread.join();
  uint32_t b = 0, a = 0;
  for (uint32_t part = 0; part < parts; part++) {
    b += before[part];
    a += after[part];
  }
  std::printf("  noise of the model, %u min:                              before %u, after %u\n", minutes, b, a);
  if (verbose) {
    for (const auto &codes : samples)
      print_codes("after", codes);
  }
}

static void describe(const char *name, std::vector<int32_t> widths) {
  std::sort(widths.begin(), widths.end());
  auto at = [&](double q) { return widths[static_cast<size_t>(q * (widths.size() - 1))]; };
  std::printf("  %-22s n %6zu  shortest %4d  10%% %4d  median %4d  90%% %5d  longest %6d\n", name, widths.size(),
              widths.front(), at(0.1), at(0.5), at(0.9), widths.back());
}

static void compare_model() {
  std::vector<int32_t> real_marks, real_spaces, marks, spaces;
  for (int32_t t : REAL_NOISE) {
    if (t > 0)
      real_marks.push_back(t);
    if (t < 0)
      real_spaces.push_back(-t);
  }
  Random random(5);
  Demodulator radio;
  std::vector<int32_t> ring(1000);
  EdgeRecorder recorder;
  recorder.set_buffer(ring.data(), ring.size());
  recorder.reset(0, false);
  bool pin = false;
  uint32_t now = 0;
  for (; now < 60000000; now += Demodulator::STEP_US) {
    float a, b;
    random.normal(a, b);
    const bool out = radio.step(0.70711f * std::hypot(a, b));
    if (out != pin) {
      recorder.edge(now, out);
      pin = out;
    }
    int32_t t;
    while (recorder.pop(t))
      (t > 0 ? marks : spaces).push_back(std::abs(t));
  }
  std::printf("noise, us\n");
  describe("recorded, carrier on", real_marks);
  describe("model, carrier on", marks);
  describe("recorded, carrier off", real_spaces);
  describe("model, carrier off", spaces);
  // A strong transmission, then nothing: how long the output stays quiet.
  double quiet = 0;
  for (int i = 0; i < 100; i++) {
    Demodulator strong;
    for (uint32_t t = 0; t < 20000; t += Demodulator::STEP_US)
      strong.step(100.0f);
    uint32_t t = 0;
    uint32_t off_at = 0;
    for (; t < 1000000; t += Demodulator::STEP_US) {
      float a, b;
      random.normal(a, b);
      const bool out = strong.step(0.70711f * std::hypot(a, b));
      if (!out && off_at == 0)
        off_at = t;
      if (out && off_at != 0)
        break;
    }
    quiet += (t - off_at) / 1000.0;
  }
  std::printf("quiet after a strong signal (40 dB): %.0f ms, README: around 90 ms\n", quiet / 100);
}

// A recording: 8 bit unsigned I/Q at 250 kS/s. Returns its envelope, one value a
// step, scaled so that the carrier is 1 and the gaps are 0.
static std::vector<float> load_envelope(const std::string &path) {
  std::vector<float> envelope;
  std::FILE *file = std::fopen(path.c_str(), "rb");
  if (file == nullptr)
    return envelope;
  uint8_t raw[8];
  while (std::fread(raw, 1, 8, file) == 8) {
    float sum = 0;
    for (int k = 0; k < 4; k++)
      sum += std::hypot(raw[2 * k] - 127.4f, raw[2 * k + 1] - 127.4f);
    envelope.push_back(sum / 4);
  }
  std::fclose(file);
  if (envelope.empty())
    return envelope;
  std::vector<float> sorted = envelope;
  std::sort(sorted.begin(), sorted.end());
  const float low = sorted[sorted.size() / 5], high = sorted[sorted.size() * 19 / 20];
  for (float &value : envelope)
    value = std::max(0.0f, (value - low) / (high - low));
  // Where the recorder stopped in the middle of a transmission, end at the last gap
  // between two frames: the old receiver only ever uses the last one.
  size_t gap = 0, end = envelope.size();
  for (size_t i = 0; i < envelope.size(); i++) {
    gap = envelope[i] < 0.5f ? gap + 1 : 0;
    if (gap * Demodulator::STEP_US >= 4500)
      end = i;
  }
  envelope.resize(end);
  return envelope;
}

// The code of a recording, one number a timing, written by truth.py next to it.
static Timings load_truth(const std::string &path) {
  Timings truth;
  std::FILE *file = std::fopen((path + ".truth").c_str(), "r");
  if (file == nullptr)
    return truth;
  int value;
  while (std::fscanf(file, "%d", &value) == 1)
    truth.push_back(value);
  std::fclose(file);
  return truth;
}

static int play(int count, char **paths) {
  const std::vector<float> levels{30, 20, 16, 14, 12, 10, 8};
  const uint32_t tries = 20;
  struct Recording {
    std::vector<float> envelope;
    Timings truth;
  };
  std::vector<Recording> recordings;
  for (int i = 0; i < count; i++) {
    Recording r{load_envelope(paths[i]), load_truth(paths[i])};
    if (r.envelope.empty() || r.truth.empty()) {
      std::printf("skipped, no recording or no .truth file: %s\n", paths[i]);
      continue;
    }
    recordings.push_back(std::move(r));
  }
  if (recordings.empty())
    return 1;
  std::vector<Tally> before(levels.size() * recordings.size()), after(before.size());
  std::vector<std::thread> threads;
  for (uint32_t part = 0; part < 8; part++) {
    threads.emplace_back([&, part] {
      for (size_t job = part; job < before.size(); job += 8) {
        const Recording &r = recordings[job / levels.size()];
        const float amplitude = std::pow(10.0f, levels[job % levels.size()] / 20.0f);
        Random random(9000 + job);
        for (uint32_t i = 0; i < tries; i++) {
          Receivers receivers(true);
          Demodulator radio;
          transmit(receivers, radio, random, 200000, 0);
          const uint32_t start = receivers.now();
          for (float value : r.envelope)
            transmit(receivers, radio, random, Demodulator::STEP_US, amplitude * value);
          transmit(receivers, radio, random, 400000, 0);
          before[job].add(receivers.before_codes, receivers.before_at, r.truth, start);
          after[job].add(receivers.after_codes, receivers.after_at, r.truth, start);
        }
      }
    });
  }
  for (std::thread &thread : threads)
    thread.join();
  std::printf("%zu recordings of real remotes, %u times each with fresh receiver noise (old gap limits set by hand)\n",
              recordings.size(), tries);
  std::printf("Most of these remotes stopped in the middle of a frame when the button was released.\n");
  std::printf("A few recordings hold a second code, which counts as another one here.\n");
  std::printf("  signal   |      code received       | other codes\n");
  std::printf("over noise |   before        after    | before after\n");
  for (size_t level = 0; level < levels.size(); level++) {
    Tally b, a;
    for (size_t r = 0; r < recordings.size(); r++) {
      b.add(before[r * levels.size() + level]);
      a.add(after[r * levels.size() + level]);
    }
    std::printf("  %5.1f dB |  %5.1f %%      %5.1f %%    | %5u  %5u\n", levels[level], 100.0 * b.received / b.presses,
                100.0 * a.received / a.presses, b.wrong + b.extra, a.wrong + a.extra);
  }
  return 0;
}

// What both would log in one minute of noise with a button pressed in the middle.
static void demo() {
  Random random(41);
  Receivers receivers(false);
  Demodulator radio;
  const size_t n = sizeof(REAL_NOISE) / sizeof(REAL_NOISE[0]);
  size_t at = 1;
  auto noise = [&](uint32_t us) {
    for (const uint32_t start = receivers.now(); receivers.now() - start < us; at = (at + 1) % n) {
      const bool silence = REAL_NOISE[at] < 0 && random.below(3000) == 0;
      receivers.run(silence ? 90000 : std::max(1, std::abs(REAL_NOISE[at])), REAL_NOISE[at] > 0);
    }
  };
  noise(30000000);
  transmit(receivers, radio, random, 200000, 0);
  const Timings sent = random_code(FAN, random);
  const float amplitude = std::pow(10.0f, 10 / 20.0f);
  for (uint32_t r = 0; r < FAN.repeats; r++) {
    for (int32_t timing : sent)
      transmit(receivers, radio, random, std::abs(timing), timing > 0 ? amplitude : 0);
    transmit(receivers, radio, random, FAN.gap_us, 0);
  }
  transmit(receivers, radio, random, 200000, 0);
  noise(30000000);
  std::printf("Simulated: one minute of noise (1.2 s recorded from a module, in a loop) and one press\n"
              "of a button, 10 dB above the noise.\n");
  auto show = [&](const char *who, const std::vector<Timings> &codes) {
    std::printf("\n  The %s receiver logs %zu code%s:\n", who, codes.size(), codes.size() == 1 ? "" : "s");
    for (const Timings &code : codes) {
      std::string text;
      for (size_t i = 0; i < code.size() && i < 8; i++)
        text += " " + std::to_string(code[i]);
      size_t off = sent.size();
      if (code.size() == sent.size() + 2) {
        off = 0;
        for (size_t i = 0; i < sent.size(); i++)
          off += std::abs(code[i + 1] - sent[i]) > 0.25 * std::abs(sent[i]);
      }
      if (off == 0) {
        std::printf("   %-46s ...  the button\n", text.c_str());
      } else if (off < 5) {
        std::printf("   %-46s ...  the button, %zu of %zu pulses wrong\n", text.c_str(), off, sent.size());
      } else {
        std::printf("   %-46s ...  noise\n", text.c_str());
      }
    }
  };
  show("old", receivers.before_codes);
  show("new", receivers.after_codes);
}

int main(int argc, char **argv) {
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode == "--model") {
    compare_model();
    return 0;
  }
  if (mode == "--play")
    return play(argc - 2, argv + 2);
  if (mode == "--demo") {
    demo();
    return 0;
  }
  if (mode == "--held") {
    Receivers::min_repeats = argc > 2 ? std::atoi(argv[2]) : 1;
    press_table(FAN, {30, 12, 10, 9, 8}, 160, 73);
    press_table(LONG, {30, 14, 12, 11, 10, 9}, 160);
    press_table(LONG, {30, 14, 12, 11, 10, 9}, 160, 36);
    press_table(SHORT_PULSES, {30, 16, 14, 12, 11, 10, 9}, 160);
    return 0;
  }
  const bool verbose = mode == "--verbose";
  press_table(FAN, {30, 20, 16, 14, 12, 11, 10, 9, 8, 7, 6}, 400);
  press_table(EV1527, {30, 14, 12, 10, 9, 8, 7}, 400);
  press_table(FAN, {30, 12, 10, 9, 8}, 160, 73);  // held for 4 s
  press_table(FAN, {30, 12, 10, 9, 8}, 400, 2);   // the shortest press that can be told from noise
  tap_table(FAN, {30, 14, 12, 10, 9, 8}, 400);
  tap_table(EV1527, {30, 12, 9}, 400);
  std::printf("\nCodes delivered while nobody sends\n");
  real_noise_hours(24, verbose);
  model_noise_minutes(60, verbose);
  return 0;
}
