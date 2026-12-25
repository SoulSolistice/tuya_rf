// Host test of tuya_rf's signal levels (components/tuya_rf/tuya_rf_signal.h).
// Run by tests/run_tests.sh.

#include "tuya_rf_signal.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace esphome::tuya_rf::signal;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

static uint32_t seed = 1;
static int random_below(int below) {
  seed = seed * 1664525u + 1013904223u;
  return (seed >> 8) % below;
}
// Receiver noise reads a few dB up and down around its level.
static int noise(int level) { return level - 4 + random_below(9); }

static void test_level() {
  SignalLevel level;
  CHECK(!level.known() && !level.has_peak() && level.above_noise() == 0);
  for (int i = 0; i < 1000; i++)
    level.sample(noise(-105));
  CHECK(level.known());
  CHECK(std::abs(level.noise_floor() + 105) <= 1);

  // A press: the peak is the remote's, and the floor stays near the noise.
  level.restart_peak();
  for (int i = 0; i < 100; i++)  // 0.5 s
    level.sample(i % 2 ? -48 : noise(-105));
  CHECK(level.peak() == -48);
  CHECK(std::abs(level.above_noise() - 57) <= 2);
  // A carrier that is on for the whole time a button is held moves it 3 dB in 1 s.
  for (int i = 0; i < 200; i++)
    level.sample(-48);
  CHECK(level.noise_floor() <= -101);

  // A room that became louder is learned within half a minute.
  for (int i = 0; i < 6000; i++)
    level.sample(noise(-85));
  CHECK(std::abs(level.noise_floor() + 85) <= 1);

  level.reset();
  CHECK(!level.known() && level.above_noise() == 0);

  // Started while a button is held: the noise is what is heard between the pulses.
  for (int i = 0; i < 40; i++)
    level.sample(i % 4 == 0 ? noise(-105) : -50);
  CHECK(level.known() && std::abs(level.above_noise() - 55) <= 5);
}

// What the radio reads on `hz` while a remote sends on `remote` at `strength`: flat
// inside the receive filter, falling off outside. Half the looks hit a pause.
static int heard(uint32_t hz, uint32_t remote, int strength) {
  const double off = std::abs(static_cast<double>(hz) - remote) / 1000;
  const int level = off < 100 ? strength : strength - static_cast<int>((off - 100) * 0.4);
  return random_below(2) ? std::max(level, noise(-105)) : noise(-105);
}

static FrequencyScan::Result scan(uint32_t from, uint32_t to, uint32_t step, uint32_t remote, int strength,
                                  uint32_t sweeps) {
  FrequencyScan scan;
  scan.start(from, to, step);
  uint32_t looks = 0;
  while (scan.sweeps() < sweeps) {
    CHECK(scan.frequency() >= from && scan.frequency() <= to);
    for (int i = 0; i < 20; i++)
      scan.sample(heard(scan.frequency(), remote, strength));
    scan.next();
    looks++;
  }
  CHECK(looks == sweeps * scan.steps());
  const auto result = scan.result();
  scan.stop();
  CHECK(!scan.active());
  return result;
}

// A button held for a minute stays a remote, and is forgotten soon when it was not
// known. A new source of noise becomes the noise in the end.
static void test_held() {
  SignalLevel level;
  level.reset(-98);
  CHECK(level.known() && level.noise_floor() == -98);
  for (int i = 0; i < 60 * 200; i++)
    level.sample(-30);
  CHECK(level.above_noise() >= 50);
  for (int i = 0; i < 30 * 60 * 200; i++)
    level.sample(-40);
  CHECK(level.above_noise() < 20);
  for (int i = 0; i < 4 * 200; i++)
    level.sample(-98 + i % 5);
  CHECK(level.noise_floor() < -78);
}

static void test_scan() {
  // Wherever the remote is in the range, it is found to better than half a step.
  for (uint32_t remote = 433050000; remote <= 434750000; remote += 10000) {
    for (int strength : {-30, -60, -85}) {
      const auto result = scan(433000000, 434800000, 100000, remote, strength, 3);
      CHECK(result.found);
      CHECK(std::abs(static_cast<double>(result.frequency) - remote) <= 60000);
      CHECK(result.frequency % 10000 == 0);
      CHECK(result.peak == strength);
    }
  }
  // Noise alone is not a remote, nor is one that is barely there.
  for (int i = 0; i < 500; i++)
    CHECK(!scan(433000000, 434800000, 100000, 0, -200, 3).found);
  CHECK(!scan(433000000, 434800000, 100000, 433900000, -98, 3).found);

  // The range is kept, and a result stays in it.
  FrequencyScan odd;
  odd.start(433000000, 433950000, 100000);
  CHECK(odd.steps() == 10);
  odd.start(1, 4000000000u, 1);
  CHECK(odd.steps() == FrequencyScan::MAX_STEPS);
  const auto edge = scan(169000000, 170000000, 100000, 170000000, -40, 3);
  CHECK(edge.found && edge.frequency <= 170000000);
}

int main() {
  test_level();
  test_held();
  test_scan();
  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("signal: all checks passed\n");
  return 0;
}
