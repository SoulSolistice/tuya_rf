// Host test for tuya_rf's sign conventions (components/tuya_rf/tuya_rf_polarity.h).
//
//   tests/run_tests.sh
//
// remote_base: positive = mark (carrier on), negative = space (carrier off).
// A frame encoded that way is sent through the transmit mapping, a model of the
// receiver hardware and the receive path (tuya_rf_receive.h); it must come back
// unchanged. Flipping either direction fails it.
//
// Hardware model: rx_pin is high while the carrier is on. Confirmed on a Tuya S11 (T1-U + SH4): before the fix, dumps
// replayed only with their own signs, and an rc_switch frame sent by
// remote_base reached the device only with every sign flipped.

#include "tuya_rf_polarity.h"
#include "tuya_rf_receive.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace esphome::tuya_rf::polarity;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

static bool rx_pin(bool carrier_on) { return carrier_on; }

// remote_base frame as tuya_rf captures it: the start gap, 24 bits of a
// fixed-code remote (base 250 us, zero = 1:3, one = 3:1), the last mark.
static std::vector<int32_t> capture_frame() {
  const char *code = "011001110101011000011000";
  std::vector<int32_t> f{-7750};
  for (const char *c = code; *c; c++) {
    if (*c == '1') {
      f.push_back(750);
      f.push_back(-250);
    } else {
      f.push_back(250);
      f.push_back(-750);
    }
  }
  f.pop_back();  // the last bit's space merges into the end gap
  return f;
}

// Transmits `frame` twice and a silence, and returns what the receiver makes of it.
static std::vector<int32_t> round_trip(const std::vector<int32_t> &frame) {
  std::vector<int32_t> ring(256);
  esphome::tuya_rf::receive::EdgeRecorder recorder;
  recorder.set_buffer(ring.data(), ring.size());
  esphome::tuya_rf::receive::CodeDecoder decoder;
  uint32_t now = 1000;
  recorder.reset(now, rx_carrier_on(rx_pin(false)));
  std::vector<int32_t> air{300};  // something before the first gap
  air.insert(air.end(), frame.begin(), frame.end());
  air.insert(air.end(), frame.begin(), frame.end());
  air.push_back(-60000);
  for (int32_t item : air) {
    recorder.edge(now, rx_carrier_on(rx_pin(tx_carrier_on(item))));
    now += static_cast<uint32_t>(std::abs(item));
  }
  recorder.edge(now, rx_carrier_on(rx_pin(true)));
  recorder.settle(now + 100, rx_carrier_on(rx_pin(true)));
  std::vector<int32_t> out;
  int32_t timing;
  while (recorder.pop(timing)) {
    if (decoder.feed(timing))
      out = decoder.code();
  }
  return out;
}

int main() {
  // Transmit: positive keys the carrier.
  CHECK(tx_carrier_on(250));
  CHECK(!tx_carrier_on(-250));

  std::vector<int32_t> want = capture_frame();
  const std::vector<int32_t> got = round_trip(want);
  CHECK(!got.empty() && got.front() < 0);  // a capture starts with the (negative) gap
  want.push_back(-50000);                  // the synthetic end pulse is a gap too
  CHECK(got == want);

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("polarity: all checks passed\n");
  return 0;
}
