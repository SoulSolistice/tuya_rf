// Host test for tuya_rf's transmit timing (components/tuya_rf/tuya_rf_timing.h).
// Run by tests/run_tests.sh.
//
// micros() wraps every 2^32 us (about 71.6 min). The old wait,
// `while (target_time_ > micros())`, stopped waiting as soon as the target
// wrapped past zero while micros() had not: every remaining edge of that send
// went out at once.

#include "tuya_rf_timing.h"

#include <cstdint>
#include <cstdio>
#include <initializer_list>

using esphome::tuya_rf::timing::ForwardClock;
using esphome::tuya_rf::timing::tick_clock;
using esphome::tuya_rf::timing::time_reached;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

// How long the transmitter's busy wait (await_target_time_) waits for `target`
// when it starts at `now`, with a clock advancing 1 us per poll.
static uint32_t waited(uint32_t now, uint32_t target) {
  uint32_t t = now;
  while (!time_reached(t, target) && t - now < 1000000u)
    t++;
  return t - now;
}

// A timer that runs on while it is read, and a tick that is counted `late` us after it
// is due unless interrupts are off. Read at every moment around a tick.
static void test_tick_clock() {
  for (uint32_t late = 0; late < 40; late++) {
    for (uint32_t start = 3900; start < 4100; start++) {
      uint32_t now = start;
      const uint32_t counted = start < 4000 + late ? 1 : 2;  // it stays so: interrupts are off
      const uint32_t got = tick_clock(
          2000, [&] { return counted; },
          [&] {
            now++;
            return now / 2000 > counted;
          },
          [&] {
            now += 2;
            return now % 2000;
          });
      CHECK(got >= start && got <= now);
    }
  }
}

// Edges every 0.1 to 1.4 ms on a clock that leaves out a tick at 50 ms, or reads one tick
// too low once: no length is off by more than that tick, and none runs backwards.
static void test_forward_clock() {
  for (int kind = 0; kind < 3; kind++) {
    for (uint32_t start : {0u, 4294960000u}) {
      ForwardClock clock;
      uint32_t t = 0, last = clock(start, 2000), off = 0, seed = 1;
      while (t < 100000) {
        seed = seed * 1103515245 + 12345;
        const uint32_t length = 100 + (seed >> 16) % 1300;
        t += length;
        const uint32_t late = kind == 1 && t >= 50000 ? 2000 : kind == 2 && t >= 50000 && t < 51500 ? 2000 : 0;
        const uint32_t now = clock(start + t - late, 2000);
        CHECK(now - last < 4000);
        off += now - last != length;
        last = now;
      }
      CHECK(off <= (kind == 0 ? 0 : 1));
    }
  }
}

int main() {
  test_tick_clock();
  test_forward_clock();
  // Plain cases.
  CHECK(!time_reached(1000, 1500));
  CHECK(time_reached(1500, 1500));
  CHECK(time_reached(1501, 1500));

  // Across the wrap: the target lies past zero, the clock just before it.
  const uint32_t near_wrap = 0xFFFFFF00u;
  const uint32_t target = near_wrap + 750;  // wraps to 0x000001EE
  CHECK(target < near_wrap);                // the case the old `target > now` got wrong
  CHECK(!time_reached(near_wrap, target));
  CHECK(time_reached(target, target));
  CHECK(waited(near_wrap, target) == 750);

  // A frame of edges straddling the wrap keeps every interval.
  const uint32_t items[] = {7750, 250, 750, 750, 250};
  uint32_t now = 0xFFFFE000u, tgt = now;
  for (uint32_t d : items) {
    tgt += d;
    const uint32_t w = waited(now, tgt);
    CHECK(w == d);
    now += w;
  }

  // A target already behind (an edge that is late) does not wait at all.
  CHECK(waited(0x10u, 0xFFFFFFF0u) == 0);

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("timing: all checks passed\n");
  return 0;
}
