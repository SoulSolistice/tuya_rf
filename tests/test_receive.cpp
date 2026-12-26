// Host test of the receive path (components/tuya_rf/tuya_rf_receive.h). Run by
// tests/run_tests.sh. Where the receiver it replaced (tests/bench/old_receiver.h)
// got something wrong, the test shows that it did.

#include "old_receiver.h"
#include "real_noise.h"
#include "tuya_rf_receive.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

using namespace esphome::tuya_rf::receive;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

using Timings = std::vector<int32_t>;

static Timings make_code(const char *bits, int32_t shorter = 380, int32_t longer = 1105) {
  Timings code;
  for (const char *bit = bits; *bit; bit++) {
    code.push_back(*bit == '1' ? longer : shorter);
    code.push_back(*bit == '1' ? -shorter : -longer);
  }
  code.pop_back();
  return code;
}

struct Recorder : EdgeRecorder {
  explicit Recorder(uint32_t size = 64) : ring(size) { this->set_buffer(this->ring.data(), size); }
  Timings take() {
    Timings out;
    int32_t timing;
    while (this->pop(timing))
      out.push_back(timing);
    return out;
  }
  std::vector<int32_t> ring;
};

// --- EdgeRecorder ---

// A spike of 30 us somewhere in a pulse. The old receiver took its first edge for
// the end of the pulse and missed the real one.
static void test_spike() {
  const uint32_t mark = 1100, space = 380;
  uint32_t old_broken = 0, places = 0;
  for (bool in_mark : {true, false}) {
    for (uint32_t at = 60; at + 90 < (in_mark ? mark : space); at += 20) {
      places++;
      Recorder recorder;
      recorder.reset(0, false);
      old_receiver::Receiver before;
      before.start(false);
      uint32_t now = 10000;
      auto edge = [&](bool carrier) {
        recorder.edge(now, carrier);
        before.edge(now, carrier);
      };
      edge(true);
      const uint32_t first = now;
      for (int pulse = 0; pulse < 3; pulse++) {
        for (bool carrier : {true, false}) {
          const uint32_t length = carrier ? mark : space;
          if (pulse == 1 && carrier == in_mark) {
            now += at;
            edge(!carrier);
            now += 30;
            edge(carrier);
            now += length - at - 30;
          } else {
            now += length;
          }
          edge(!carrier);
        }
      }
      const int32_t running = recorder.settle(now + 200, true);
      CHECK(recorder.take() == (Timings{1100, -380, 1100, -380, 1100, -380}));
      CHECK(running == 200);
      const auto &s = before.store_;
      bool good = s.buffer_write_at - s.buffer_read_at == 7;
      for (uint32_t i = 0; good && i < 7; i++)
        good = s.buffer[s.buffer_read_at + 1 + i] - first == i / 2 * (mark + space) + (i % 2) * mark;
      old_broken += !good;
    }
  }
  CHECK(old_broken == places);
}

// `filter` can be raised to about half the shortest pulse: longer spikes go, the
// pulses stay as they are.
static void test_long_filter() {
  Recorder recorder;
  recorder.set_filter_us(150);
  recorder.reset(0, false);
  uint32_t now = 10000;
  bool level = false;
  for (int32_t t : {350, -140, 610, -350, 140, -910, 350, -1050}) {  // spikes: -140, 140
    level = t > 0;
    recorder.edge(now, level);
    now += std::abs(t);
  }
  recorder.settle(now, level);
  CHECK(recorder.take() == (Timings{1100, -1400, 350}));
}

// Whatever the pin does, no time is lost: the timings and the pulse in progress add
// up to the time since the first edge, and marks and spaces alternate.
static void test_time_adds_up() {
  uint32_t seed = 1;
  auto random = [&](uint32_t below) {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) % below;
  };
  for (int round = 0; round < 2000; round++) {
    Recorder recorder(256);
    uint32_t now = 0xFFFF0000u + random(0x10000);  // across the clock's wrap, often
    bool level = random(2);
    recorder.reset(now, level);
    uint32_t begun = 0;
    bool any = false;
    int64_t sum = 0;
    int32_t last = 0;
    for (int i = 0; i < 100; i++) {
      now += random(4) == 0 ? 1 + random(49) : 50 + random(3000);
      if (random(8) != 0)  // sometimes both edges of a spike go unseen
        level = !level;
      recorder.edge(now, level);
      if (random(5) == 0)
        recorder.settle(now + 1, level);
      for (int32_t timing : recorder.take()) {
        CHECK(std::abs(timing) >= 50);
        if (any)
          CHECK((timing > 0) != (last > 0));
        any = true;
        last = timing;
        sum += std::abs(timing);
      }
    }
    if (!any)
      continue;
    now += 60;
    const int32_t running = recorder.settle(now, level);
    for (int32_t timing : recorder.take())
      sum += std::abs(timing);
    // begun: the recording starts at the first confirmed edge.
    begun = now - static_cast<uint32_t>(sum) - std::abs(running);
    CHECK(begun - 0xFFFF0000u < 0x10000u + 60000u);
    CHECK((running > 0) == level || std::abs(running) > 0);
  }
}

// A full buffer leaves a 0 where timings are missing, never two pulses run together.
static void test_overflow() {
  Recorder recorder(8);
  recorder.reset(0, false);
  uint32_t now = 1000;
  bool level = false;
  for (int i = 0; i < 40; i++) {
    level = !level;
    recorder.edge(now += 100 + i, level);
  }
  Timings got = recorder.take();
  CHECK(got.size() == 7);
  for (int i = 0; i < 6; i++) {
    level = !level;
    recorder.edge(now += 500, level);
  }
  got = recorder.take();
  CHECK(!got.empty() && got[0] == 0);
  for (size_t i = 1; i < got.size(); i++)
    CHECK(got[i] != 0 && (i < 3 || std::abs(got[i]) == 500));
}

// --- the shape of a code ---

static Timings frame_of(const Timings &code, int32_t gap = -6042) {
  Timings frame{gap};
  frame.insert(frame.end(), code.begin(), code.end());
  return frame;
}

static void test_shape() {
  const Timings fan = make_code("110000000100101101010110100100110");
  // As captured (tuya.yaml, button "play-pause").
  const Timings captured{-6027, 1093, -375,  1145, -355,  375,  -1093, 406,  -1094, 389,  -1079, 406,
                         -1094, 374,  -1114, 386,  -1094, 374,  -1094, 1145, -354,  1096, -373,  406,
                         -1094, 1145, -323,  1125, -375,  375,  -1114, 1104, -375,  406,  -1094, 1114,
                         -354,  406,  -1093, 1125, -344,  1145, -386,  1093, -375,  375,  -1114, 355,
                         -1093, 1125, -406,  344,  -1145, 355,  -1124, 344,  -1125, 1114, -386,  1093};
  CHECK(is_code(frame_of(fan)) && is_flawless_code(frame_of(fan)));
  CHECK(is_code(captured) && is_flawless_code(captured));
  // A preamble (AC123 blinds: 4.8 ms on, 1.5 ms off) may stand out, a pulse in the middle not.
  Timings blinds = make_code("0110001100110010000001010001101001", 364, 724);
  blinds.insert(blinds.begin(), {4808, -1508});
  CHECK(is_code(frame_of(blinds)) && is_flawless_code(frame_of(blinds)));
  Timings damaged = fan;
  damaged[20] += -damaged[21] + damaged[22];  // the space between two marks filled by noise
  damaged.erase(damaged.begin() + 21, damaged.begin() + 23);
  CHECK(!is_flawless_code(frame_of(damaged)));
  // Too short to be anything.
  CHECK(!is_code(frame_of(make_code("101010"))));
  CHECK(is_code(frame_of(make_code("10101010"))) && !is_flawless_code(frame_of(make_code("10101010"))));

  // Cleaning takes the jitter out and moves nothing far.
  Timings clean = captured;
  group_widths(clean);
  for (size_t i = 1; i < clean.size(); i++) {
    const int32_t nominal = std::abs(captured[i]) < 700 ? 380 : 1105;
    CHECK((clean[i] > 0) == (captured[i] > 0));
    CHECK(std::abs(std::abs(clean[i]) - nominal) <= 25);
  }
  CHECK(clean[0] == captured[0]);
  // Widths a remote keeps 100 us apart stay apart.
  Timings near{-6000};
  for (int i = 0; i < 24; i++) {
    near.push_back(i % 3 ? 400 : 500);
    near.push_back(-1000);
  }
  near.pop_back();
  Timings near_clean = near;
  group_widths(near_clean);
  CHECK(near_clean == near);
  // Two strays past the end of a group (a weak signal) do not make a symbol.
  Timings stray{-6000};
  for (int i = 0; i < 24; i++) {
    stray.push_back(i == 5 ? 290 : i == 9 ? 490 : 380);
    stray.push_back(-1100);
  }
  stray.pop_back();
  group_widths(stray);
  for (size_t i = 1; i < stray.size(); i += 2)
    CHECK(std::abs(stray[i] - 380) <= 5);
}

// --- CodeDecoder ---

static const Timings A = make_code("110000000100101101010110100100110");
static const Timings B = make_code("110000000100101101010110111000111");

static bool is(const Timings &got, const Timings &code) {
  if (got.size() != code.size() + 2 || got.front() > -4500 || got.back() != -50000)
    return false;
  for (size_t i = 0; i < code.size(); i++) {
    if (std::abs(got[i + 1] - code[i]) > 5)
      return false;
  }
  return true;
}

// Every order of five of these pieces (59049, each with min_repeats 1, 2 and 3),
// checked against what a press means.
// "Lost" is a gap in the recording, "silence" outlasts any press.
enum Piece { FRAME_A, FRAME_B, DAMAGED, NOISE, END, LOST, CARRIER, SILENCE, RESET, PIECES };

struct Decoder : CodeDecoder {
  size_t candidates() const { return this->candidates_.size(); }
  size_t frame_size() const { return this->frame_.size(); }
};

static void check_order(const std::vector<Piece> &order, uint32_t min_repeats) {
  Decoder decoder;
  decoder.settings.min_repeats = min_repeats;
  // The specification: complete frames of A and B since the press began, how many
  // others came with them, and what was delivered.
  uint32_t whole[2] = {0, 0}, delivered[2] = {0, 0}, others = 0;
  bool between[2] = {false, false};  // whether one stood between two of the remote's gaps
  int open = -1;                     // the frame waiting for the gap that completes it
  uint32_t damages = 0, noises = 0;
  std::vector<Timings> codes;
  bool bad = false;

  auto feed = [&](const Timings &timings) {
    for (int32_t timing : timings) {
      if (decoder.feed(timing))
        codes.push_back(decoder.code());
    }
  };
  auto new_press = [&] {
    whole[0] = whole[1] = delivered[0] = delivered[1] = others = 0;
    between[0] = between[1] = false;
  };
  auto complete = [&](bool own_gap) {
    if (open == 0 || open == 1) {
      whole[open]++;
      between[open] |= own_gap;
    }
    if (open == 2)
      others++;
    open = -1;
  };
  for (Piece piece : order) {
    codes.clear();
    bool ended = false;
    switch (piece) {
      case FRAME_A:
      case FRAME_B:
        complete(true);
        feed(frame_of(piece == FRAME_A ? A : B));
        open = piece == FRAME_A ? 0 : 1;
        break;
      case DAMAGED: {
        complete(true);
        Timings damaged = A;  // another pulse lost each time
        const size_t at = 10 + 2 * damages++;
        damaged[at] += -damaged[at + 1] + damaged[at + 2];
        damaged.erase(damaged.begin() + at + 1, damaged.begin() + at + 3);
        feed(frame_of(damaged));
        open = 2;
        break;
      }
      case NOISE: {
        Timings noise{-407, 656, -1914, 650, -402, 532, -1709, 1290, -634, 590, -212, 2752, -283};
        noises++;  // other noise each time, as noise is
        for (size_t i = 0; i < noise.size(); i++)
          noise[i] += noise[i] * static_cast<int32_t>((i * noises) % 5) / 4;
        feed(noise);
        open = -1;
        break;
      }
      case END:
        complete(false);
        feed({-60000});
        ended = true;
        break;
      case LOST:
        feed({0});
        open = -1;
        break;
      case CARRIER:
        feed({25000});
        open = -1;
        break;
      case SILENCE:
        complete(false);
        if (decoder.idle(-60000))  // what loop() sees while it lasts
          codes.push_back(decoder.code());
        // The press ends without another edge: a radio that died sends none.
        bad |= decoder.idle(-1000000) || decoder.in_press();
        ended = true;
        break;
      case RESET:
        decoder.reset();
        open = -1;
        new_press();
        break;
      default:
        break;
    }
    bad |= decoder.candidates() > 3;
    // Only what was sent, whole, often enough, and once.
    for (const Timings &code : codes) {
      const int which = is(code, A) ? 0 : is(code, B) ? 1 : -1;
      if (which < 0 || delivered[which]++ > 0) {
        bad = true;
        continue;
      }
      const uint32_t needed = std::max<uint32_t>(delivered[1 - which] ? 3 : 2, min_repeats);
      const bool lone = min_repeats == 1 && ended && between[which] && !between[1 - which];
      bad |= whole[which] < needed && !lone;
    }
    // Everything that was sent often enough came out, unless other frames crowded it out.
    for (int which : {0, 1}) {
      if (whole[which] >= std::max<uint32_t>(delivered[1 - which] ? 3 : 2, min_repeats) && others < 2)
        bad |= delivered[which] != 1;
    }
    // Without two equal frames, the only one between two gaps is given when the press
    // ends. Two different ones, or one that may be cut off, are not.
    if (ended && min_repeats == 1 && whole[0] < 2 && whole[1] < 2 && others < 2)
      bad |= delivered[0] + delivered[1] != (between[0] != between[1] ? 1 : 0);
    if (min_repeats > 1 && whole[0] < 2 && whole[1] < 2)
      bad |= delivered[0] + delivered[1] != 0;
    if (piece == SILENCE) {
      codes.clear();
      feed({-1000000});
      bad |= !codes.empty();
    }
    if (ended) {
      bad |= decoder.in_press();
      new_press();
    }
  }
  if (bad) {
    failures++;
    if (failures < 10) {
      std::printf("FAIL order (%u equal frames needed):", min_repeats);
      for (Piece piece : order)
        std::printf(" %d", piece);
      std::printf("\n");
    }
  }
}

// In several processes: under the sanitizers it takes ten seconds in one.
// Marks too short and spaces too long by the same amount go back to what was sent. What
// a remote does on purpose stays.
static void test_even_out() {
  for (int32_t off : {-40, -31, -12, 0, 20}) {
    Timings code{-12000 + off}, sent{-12000};
    for (int bit = 0; bit < 24; bit++) {
      const bool one = (0x59D61C >> bit) & 1;
      for (int32_t timing : {one ? 1200 : 400, one ? -400 : -1200}) {
        sent.push_back(timing);
        code.push_back(timing + off);
      }
    }
    even_out(code);
    for (size_t i = 0; i < code.size(); i++)
      CHECK(std::abs(code[i] - sent[i]) <= 1);
  }
  // Also on the way from frames to a code.
  CodeDecoder decoder;
  int codes = 0;
  for (int frame = 0; frame < 4; frame++) {
    codes += decoder.feed(-12030);
    for (int bit = 0; bit < 24; bit++) {
      const bool one = (0x59D61C >> bit) & 1;
      codes += decoder.feed(one ? 1170 : 370);
      codes += decoder.feed(one ? -430 : -1230);
    }
    codes += decoder.feed(400 - 30);
  }
  CHECK(codes == 1);
  for (int32_t timing : decoder.code()) {
    const int32_t width = std::abs(timing);
    CHECK(width == 12000 || width == 50000 || width == 400 || width == 1200);
  }
  // Pulses of one width with short and long pauses, two pairs that differ in different
  // ways, and widths of marks that no space has.
  const Timings others[] = {{-9000, 500, -1000, 500, -2000, 500, -4000, 500},
                            {-9000, 400, -430, 1200, -1130, 400, -1130, 1200},
                            {-9000, 300, -900, 300, -900, 300}};
  for (const Timings &other : others) {
    Timings code = other;
    even_out(code);
    CHECK(code == other);
  }
}

static void test_every_order() {
  static constexpr uint32_t PARTS = 8;
  uint32_t total = 1;
  for (int i = 0; i < 5; i++)
    total *= PIECES;
  std::fflush(stdout);
  for (uint32_t part = 0; part < PARTS; part++) {
    if (fork() != 0)
      continue;
    failures = 0;
    for (uint32_t all = part; all < total; all += PARTS) {
      std::vector<Piece> order;
      uint32_t rest = all;
      for (int i = 0; i < 5; i++) {
        order.push_back(static_cast<Piece>(rest % PIECES));
        rest /= PIECES;
      }
      for (uint32_t min_repeats : {1u, 2u, 3u})
        check_order(order, min_repeats);
    }
    std::fflush(stdout);
    _exit(failures ? 1 : 0);
  }
  for (uint32_t part = 0; part < PARTS; part++) {
    int status = 1;
    CHECK(wait(&status) > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0);
  }
}

// Which gap does what, to the microsecond.
static void test_gaps() {
  struct {
    int32_t gap;
    bool closes, opens;
  } const cases[] = {{-5999, false, true},  {-6000, true, true},   {-19999, true, true},
                     {-20000, true, false}, {-49999, true, false}, {-50000, true, true}};
  for (const auto &c : cases) {
    CodeDecoder decoder;
    decoder.settings.start_max_us = 20000;
    decoder.feed(-6000);
    CHECK(decoder.in_frame() && decoder.frames() == 1);
    for (int32_t timing : A)
      decoder.feed(timing);
    // The longest gap ends the press as well.
    const bool ends = c.gap == -50000;
    CHECK(!decoder.feed(c.gap));
    CHECK(decoder.in_press() == (c.closes && !ends));
    CHECK(decoder.in_frame() == c.opens);
    CHECK(decoder.frames() == (c.closes && c.opens ? 2u : 1u));
  }
}

static void test_press() {
  // Delivered with the second frame, not at the end, and averaged over both.
  CodeDecoder decoder;
  Timings jitter = A;
  for (size_t i = 0; i < jitter.size(); i++)
    jitter[i] += (i % 3 - 1) * 30;
  uint32_t came = 0;
  for (int frame = 0; frame < 7; frame++) {
    for (int32_t timing : frame_of(frame % 2 ? jitter : A)) {
      if (decoder.feed(timing)) {
        came++;
        CHECK(frame == 2);  // the gap that opens the third completes the second
        CHECK(decoder.repeats() == 2);
        CHECK(is(decoder.code(), A) || decoder.code().size() == A.size() + 2);
        for (size_t i = 0; i < A.size(); i++)
          CHECK(std::abs(decoder.code()[i + 1] - A[i]) <= 16);
      }
    }
  }
  CHECK(came == 1);
  CHECK(!decoder.idle(-49999));
  CHECK(!decoder.idle(-60000));

  // Noise runs into the first frame. Its end is enough to confirm the second.
  for (int32_t noise = 1; noise <= 12; noise++) {
    CodeDecoder two;
    two.feed(-6900);
    for (int32_t i = 0; i < noise; i++) {
      two.feed(230 + 70 * i);
      two.feed(i == noise - 1 ? -1700 : -500 - 190 * i);
    }
    for (int32_t timing : A)
      CHECK(!two.feed(timing));
    for (int32_t timing : frame_of(A))
      CHECK(!two.feed(timing));
    CHECK(two.idle(-50000) && is(two.code(), A) && two.repeats() == 2);
  }
  // The receiver was turned on during the first frame.
  for (size_t missed : {10u, 11u, 30u}) {
    CodeDecoder late;
    for (int32_t timing : Timings(A.begin() + missed, A.end()))
      CHECK(!late.feed(timing));
    for (int32_t timing : frame_of(A))
      CHECK(!late.feed(timing));
    CHECK(!late.idle(-50000));  // the second frame may be cut off, for all it knows
  }
  // Regular bits: any part of such a code is also the end of the whole one, and still
  // is no code.
  for (const char *bits : {"010101010101010101010101010101010", "000000000000000000000000000000000",
                           "001100110011001100110011001100110", "000000000000000000000000000000001"}) {
    const Timings regular = make_code(bits);
    for (size_t cut = 1; cut < regular.size(); cut += 2) {  // the last pulse is a mark
      CodeDecoder decoder;
      decoder.feed(-6900);
      for (int32_t timing : {400, -900, 700, -2000})
        decoder.feed(timing);
      for (int32_t timing : regular)
        CHECK(!decoder.feed(timing));
      for (int32_t timing : frame_of(Timings(regular.begin(), regular.begin() + cut)))
        CHECK(!decoder.feed(timing));
      CHECK(!decoder.idle(-50000));
    }
  }

  // A second code in the same press, as some remotes send when released, needs more
  // than two frames. Damaged frames between good ones never get there.
  CodeDecoder release;
  uint32_t first_code = 0, second_code = 0;
  for (int frame = 0; frame < 12; frame++) {
    for (int32_t timing : frame_of(frame < 7 ? A : B)) {
      if (release.feed(timing))
        (is(release.code(), A) ? first_code : second_code)++;
    }
  }
  CHECK(first_code == 1 && second_code == 1);

  // Two codes in turn: each comes once.
  for (uint32_t needed : {1u, 2u, 3u}) {
    CodeDecoder turns;
    turns.settings.min_repeats = needed;
    uint32_t a = 0, b = 0;
    for (int frame = 0; frame < 12; frame++) {
      for (int32_t timing : frame_of(frame % 2 ? B : A)) {
        if (turns.feed(timing))
          (is(turns.code(), A) ? a : b)++;
      }
    }
    b += turns.idle(-60000);
    CHECK(a == 1 && b == 1);
  }

  // A pulse longer than any remote's: what follows is not the beginning of a frame.
  CodeDecoder leader;
  for (int frame = 0; frame < 4; frame++) {
    for (int32_t timing : {-8000, 24000, -3000})
      CHECK(!leader.feed(timing));
    for (int32_t timing : A)
      CHECK(!leader.feed(timing));
  }
  CHECK(!leader.idle(-60000));

  // A button released in the middle of a frame. The part looks like a code, and is not
  // taken for one, wherever it is cut, after noise or silence, alone or behind a whole
  // frame.
  for (size_t cut = 1; cut < A.size(); cut++) {
    const Timings part(A.begin(), A.begin() + cut);
    for (int32_t before : {-6042, -90000}) {
      CodeDecoder alone;
      for (int32_t timing : frame_of(part, before))
        CHECK(!alone.feed(timing));
      CHECK(!alone.idle(-60000));

      CodeDecoder tap;
      for (int32_t timing : frame_of(A, before))
        CHECK(!tap.feed(timing));
      for (int32_t timing : frame_of(part))
        CHECK(!tap.feed(timing));
      const bool taken = tap.idle(-60000);
      CHECK(taken == (before == -6042));  // the whole one stood between two gaps
      CHECK(!taken || is(tap.code(), A));
    }
    // A dropout splits a frame. Neither half is a code. (One that lasts as long as the
    // remote's own gap, to 0.4 ms, cannot be told from it.)
    for (int32_t dropout : {-5000, -8000, -20000}) {
      if (A[cut] > 0)
        continue;
      CodeDecoder split;
      Timings torn = frame_of(A);
      torn[cut + 1] = dropout;
      for (int32_t timing : torn)
        CHECK(!split.feed(timing));
      CHECK(!split.idle(-60000));
    }
  }

  // A strong press of which only the last frame came through: noise, the remote's gap, the
  // frame, silence, or noise after a gap longer than the remote's. Not so with a weak one,
  // with more bits than whole bytes, an odd pulse, no gap before, a shorter one after,
  // min_repeats 2, or another flawless frame that differs.
  enum { GOOD, WEAK, NOT_BYTES, ODD_PULSE, NO_GAP, SHORT_AFTER, TWICE, ANOTHER, CASES };
  for (int which = GOOD; which < CASES; which++) {
    for (bool noise_after : {false, true}) {
      CodeDecoder last;
      last.set_strong(which != WEAK);
      last.settings.min_repeats = which == TWICE ? 2 : 1;
      Timings code = A;
      if (which == NOT_BYTES)
        code.resize(code.size() - 2);
      if (which == ODD_PULSE)
        code[20] = -4000;
      for (int32_t timing : {-9000, 340, -640, 420, -870, 610, -300, 2900, -280, 1130, -470})
        CHECK(!last.feed(timing));
      if (which == ANOTHER) {
        for (int32_t timing : frame_of(B, -6900))
          CHECK(!last.feed(timing));
        for (int32_t timing : {-7900, 340, -640, 420, -870, 610, -300, 2900, -280, 1130, -470})
          CHECK(!last.feed(timing));
      }
      for (int32_t timing : frame_of(code, which == NO_GAP ? -3000 : which == SHORT_AFTER ? -9000 : -6042))
        CHECK(!last.feed(timing));
      if (which == SHORT_AFTER) {
        for (int32_t timing : {-6500, 340})
          CHECK(!last.feed(timing));
      }
      bool taken = false;
      if (noise_after) {
        taken = last.feed(-21000);
        for (int i = 0; i < 400; i++)
          taken |= last.feed(i % 2 ? -640 - i : 340 + 7 * (i % 90));
      } else {
        taken = last.idle(-50000);
      }
      CHECK(taken == (which == GOOD));
      CHECK(!taken || (is(last.code(), A) && last.repeats() == 1));
    }
  }
  // Cut off when the button was released: no part is taken when the end of the frame before
  // it came through. After pure noise only one cut after whole bytes passes for a code.
  Timings noise{-9000};
  for (int32_t timing : {340, -640, 420, -870, 610, -300, 2900, -280, 1130, -470, 3300})
    noise.push_back(timing);
  for (size_t cut = 1; cut < A.size(); cut += 2) {
    const Timings part(A.begin(), A.begin() + cut);
    for (size_t clean = 0; clean <= A.size(); clean++) {  // pulses at the end of the first frame
      if (clean > 0 && clean < 12)
        continue;
      CodeDecoder strong;
      strong.set_strong(true);
      Timings first = noise;
      first.insert(first.end(), A.end() - clean, A.end());
      if (clean % 2 == 0 && clean > 0)
        first.erase(first.begin() + 11);  // marks and spaces in turn
      for (int32_t timing : first)
        CHECK(!strong.feed(timing));
      for (int32_t timing : frame_of(part))
        CHECK(!strong.feed(timing));
      const bool taken = strong.idle(-60000);
      CHECK(!taken || (clean == 0 && (cut / 2) % 8 == 0) || is(strong.code(), A));
    }
    // The first frame of a strong remote as one long pulse, with or without its end.
    for (size_t clean : {0, 2, 12, 23, 24}) {
      CodeDecoder swallowed;
      swallowed.set_strong(true);
      Timings first{-9000, 340, -640, 24000};
      if (clean % 2 == 1)
        first.push_back(-500);
      first.insert(first.end(), A.end() - clean, A.end());
      bool taken = false;
      for (int32_t timing : first)
        CHECK(!swallowed.feed(timing));
      for (int32_t timing : frame_of(part))
        CHECK(!swallowed.feed(timing));
      taken = swallowed.idle(-60000);
      CHECK(!taken || is(swallowed.code(), A) || (clean < 12 && (cut / 2) % 8 == 0));
      CHECK(taken || cut + 1 < A.size());
    }
    // After silence nothing tells where the frame began.
    CodeDecoder silent;
    silent.set_strong(true);
    for (int32_t timing : frame_of(part, -90000))
      CHECK(!silent.feed(timing));
    CHECK(!silent.idle(-60000));
  }

  // As a real remote came in close to the hub, one long pulse in place of its first frame.
  CodeDecoder close_by;
  close_by.set_strong(true);
  for (int32_t timing :
       {-1200, 28000, -7482, 300, -687, 750, -250, 719, -250, 219, -719, 281, -719, 750, -218, 719, -250, 719,
        -250,  250,   -719,  719, -250, 250, -718, 719, -250, 250, -750, 719, -219, 750, -218, 282, -687, 250,
        -719,  250,   -750,  219, -719, 750, -219, 281, -687, 250, -750, 219, -750, 719, -250, 250})
    CHECK(!close_by.feed(timing));
  CHECK(close_by.idle(-50000) && close_by.code().size() == 51 && close_by.repeats() == 1);

  // Three frames, noise in the first and the last: the middle one is whole.
  CodeDecoder once;
  for (int32_t timing : {-6042, 1105, -300, 210, -900})
    once.feed(timing);
  once.feed(1105);
  for (int32_t timing : frame_of(A))
    CHECK(!once.feed(timing));
  for (int32_t timing : {-6042, 380, -1105, 250, -200, 990})
    CHECK(!once.feed(timing));
  CHECK(!once.idle(-49999));
  CHECK(once.idle(-50000));
  CHECK(is(once.code(), A) && once.repeats() == 1);
  CHECK(!once.idle(-50100));
  CHECK(!once.feed(-90000));

  // After a silence two frames are enough, the first counts.
  CodeDecoder quiet;
  quiet.feed(-3000000);
  for (int32_t timing : A)
    CHECK(!quiet.feed(timing));
  for (int32_t timing : frame_of(A))
    CHECK(!quiet.feed(timing));
  CHECK(quiet.idle(-50000) && is(quiet.code(), A) && quiet.code().front() == -6042);

  // A steady tone is not a code, unless it repeats: switches can all be off.
  const Timings steady = make_code("000000000000000000000000");
  CHECK(is_code(frame_of(steady)) && !is_flawless_code(frame_of(steady)));

  // Remotes with a longer pause between their frames. Past end_pulse every frame is a
  // press of its own, and one alone is not enough.
  for (int32_t pause : {-30000, -49000, -60000}) {
    CodeDecoder slow;
    uint32_t codes = 0;
    slow.feed(-400);
    for (int frame = 0; frame < 4; frame++) {
      for (int32_t timing : frame_of(A, pause))
        codes += slow.feed(timing) && is(slow.code(), A);
    }
    codes += slow.idle(-60000);
    CHECK(codes == (pause == -60000 ? 0u : 1u));  // apart, no two are in one press
  }

  // The advice for those: end_pulse 100 ms, with start_pulse_max just below it.
  CodeDecoder patient;
  patient.settings.start_max_us = 99999;
  patient.settings.end_us = 100000;
  uint32_t patient_codes = 0;
  for (int frame = 0; frame < 4; frame++) {
    for (int32_t timing : frame_of(A, -60000))
      patient_codes += patient.feed(timing);
  }
  patient_codes += patient.idle(-100000);
  CHECK(patient_codes == 1);

  // A frame cut short, as most remotes send when the button is released, is not a
  // repeat of the whole one, whichever comes first.
  for (bool short_first : {false, true}) {
    CodeDecoder cut;
    const Timings part(A.begin(), A.begin() + 45);
    bool got = false;
    for (int frame = 0; frame < 2; frame++) {
      for (int32_t timing : frame_of((frame == 0) == short_first ? part : A))
        got |= cut.feed(timing);
    }
    got |= cut.feed(-6000);
    CHECK(!got);
  }

  // A carrier that stays on ends a press as silence does.
  CodeDecoder stuck;
  for (int32_t timing : frame_of(A))
    stuck.feed(timing);
  stuck.feed(-6042);
  CHECK(stuck.in_press() && !stuck.idle(100000) && stuck.in_press());
  stuck.idle(300000);
  CHECK(!stuck.in_press());

  // More damaged frames in a row than there is room for do not push the code out.
  Decoder pushed;
  uint32_t times = 0;
  auto give = [&](const Timings &timings) {
    for (int32_t timing : timings)
      times += pushed.feed(timing) && is(pushed.code(), A);
  };
  give(frame_of(A));
  give(frame_of(A));
  for (int damage = 0; damage < 5; damage++) {
    Timings damaged = A;
    const size_t at = 10 + 6 * damage;
    damaged[at] += -damaged[at + 1] + damaged[at + 2];
    damaged.erase(damaged.begin() + at + 1, damaged.begin() + at + 3);
    give(frame_of(damaged));
  }
  give(frame_of(A));
  give(frame_of(A));
  give({-60000});
  CHECK(times == 1);

  // A code delivered once stays delivered for the whole press, also when frames that
  // noise damaged in different places crowd in behind it.
  CodeDecoder crowded;
  uint32_t deliveries = 0;
  auto play = [&](CodeDecoder &decoder, const Timings &timings) {
    for (int32_t timing : timings)
      deliveries += decoder.feed(timing) && is(decoder.code(), A);
  };
  play(crowded, frame_of(A));
  play(crowded, frame_of(A));
  for (int damage = 0; damage < 3; damage++) {
    Timings damaged = A;
    const size_t at = 10 + 6 * damage;
    damaged[at] += -damaged[at + 1] + damaged[at + 2];
    damaged.erase(damaged.begin() + at + 1, damaged.begin() + at + 3);
    play(crowded, frame_of(damaged));
    play(crowded, frame_of(A));
  }
  play(crowded, frame_of(A));
  play(crowded, {-60000});
  CHECK(deliveries == 1);

  // Two quick taps are two presses, with silence between them or, from a weak remote,
  // noise.
  for (bool silence : {true, false}) {
    CodeDecoder taps;
    deliveries = 0;
    for (int tap = 0; tap < 3; tap++) {
      play(taps, frame_of(A));
      play(taps, frame_of(A));
      play(taps, frame_of(A));
      if (silence) {
        play(taps, {-60000});
      } else {
        play(taps, {-6000});
        for (int32_t noise = 0, i = tap * 200; noise < 250000; i++) {
          play(taps, {REAL_NOISE[i]});
          noise += std::abs(REAL_NOISE[i]);
        }
      }
    }
    CHECK(deliveries == 3);
  }

  // A code that looks like none, with three widths or a random look, still is one when
  // it repeats, and only then.
  Timings three;
  for (int i = 0; i < 12; i++) {
    three.push_back(400 * (1 + i % 3));
    three.push_back(-400 * (1 + (i / 2) % 3));
  }
  three.pop_back();
  const Timings strange{205, -1833, 640, -377, 1490, -950, 260, -2875, 890, -210, 430, -640, 1130, -3100, 300};
  for (const Timings &code : {three, strange}) {
    CHECK(!is_code(frame_of(code)));
    CodeDecoder decoder;
    bool lone = false, repeated = false;
    for (int32_t timing : frame_of(code))
      lone |= decoder.feed(timing);
    lone |= decoder.feed(-60000);
    CHECK(!lone);
    for (int frame = 0; frame < 3; frame++) {
      for (int32_t timing : frame_of(code))
        repeated |= decoder.feed(timing);
    }
    CHECK(repeated && is(decoder.code(), code) && decoder.repeats() == 2);
  }

  // Two codes whose widths lie close together are not taken for one.
  CodeDecoder close;
  const Timings first = make_code("110100101101001011010010", 200, 350);
  const Timings second = make_code("110100101101001011010100", 200, 350);
  for (const Timings &code : {first, second}) {
    for (int32_t timing : frame_of(code))
      CHECK(!close.feed(timing));
  }
  CHECK(!close.feed(-6000));

  // Frames longer than the limit are dropped, not grown without end.
  Decoder endless;
  endless.feed(-6000);
  for (int i = 0; i < 100000; i++)
    CHECK(!endless.feed(i % 2 ? -400 : 400));
  CHECK(endless.frame_size() <= endless.settings.max_timings);
}

// The noise of a real module, with a silence after every dump and in the middle of
// each: nothing. The old receiver made codes of it.
static void test_real_noise() {
  uint32_t old_codes = 0;
  for (uint32_t shift = 0; shift < 916; shift += 7) {
    Recorder recorder(1000);
    recorder.reset(0, false);
    CodeDecoder decoder;
    old_receiver::Receiver before;
    before.start(false);
    uint32_t now = 1000;
    const size_t n = sizeof(REAL_NOISE) / sizeof(REAL_NOISE[0]);
    for (size_t i = 0; i < n; i++) {
      int32_t timing = REAL_NOISE[(i + shift) % n];
      if (timing == 0)
        continue;
      if (i % 100 == 99 && timing < 0)
        timing = -90000;
      recorder.edge(now, timing > 0);
      before.edge(now, timing > 0);
      now += std::abs(timing);
      old_codes += before.loop();
      const int32_t running = recorder.settle(now, timing > 0);
      int32_t recorded;
      while (recorder.pop(recorded))
        CHECK(!decoder.feed(recorded));
      CHECK(!decoder.idle(running));
    }
  }
  CHECK(old_codes > 0);
}

// Issue 6 upstream: receiver off in the middle of a frame, on again, one silence.
// The old one went on where it had stopped, through whatever its buffer held; stopped
// in a space, it made a code of it.
static void test_no_ghost() {
  uint32_t old_codes = 0;
  for (size_t heard = 1; heard < A.size(); heard++) {
    old_receiver::Receiver before;
    Recorder recorder(1000);
    CodeDecoder decoder;
    uint32_t now = 1000, codes = 0;
    auto play = [&](const Timings &timings) {
      for (int32_t timing : timings) {
        before.edge(now, timing > 0);
        recorder.edge(now, timing > 0);
        now += std::abs(timing);
        old_codes += before.loop();
        const int32_t running = recorder.settle(now, timing > 0);
        int32_t recorded;
        while (recorder.pop(recorded))
          codes += decoder.feed(recorded);
        codes += decoder.idle(running);
      }
    };
    before.start(false);
    recorder.reset(now, false);
    play({500, -7000});
    play(Timings(A.begin(), A.begin() + heard));
    // Off: the interrupt is detached. On: what set_receiver(true) did and does.
    now += 3000000;
    before.start(false);
    recorder.reset(now, false);
    decoder.reset();
    play({300, -60000, 400, -400});
    CHECK(codes == 0);
  }
  CHECK(old_codes >= A.size() / 2);
}

int main() {
  test_spike();
  test_long_filter();
  test_time_adds_up();
  test_overflow();
  test_shape();
  test_even_out();
  test_gaps();
  test_press();
  test_real_noise();
  test_no_ghost();
  test_every_order();
  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("receive: all checks passed\n");
  return 0;
}
