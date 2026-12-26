// Host test of the component itself: tuya_rf_libretiny.cpp, radio.c and the CMOSTEK
// driver, unchanged, on stand-ins for ESPHome (tests/stubs) and for the CMT2300A
// (FakeChip, at the level of its registers). Run by tests/run_tests.sh.
//
// It checks what the logic tests cannot: that every way out of a send, a search or
// a radio failure leaves the radio receiving on the configured frequency, and that
// nothing recorded while it was not receiving comes out as a code.

#define USE_LIBRETINY

#include "Arduino.h"
#include "esphome/core/application.h"
#include "tuya_rf.h"
#include "radio.h"
#include "real_noise.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

using Timings = std::vector<int32_t>;

static constexpr uint8_t TX_PIN = 20, RX_PIN = 22;

// The registers the driver uses, with the chip's state machine behind them.
struct FakeChip {
  uint8_t regs[128]{};
  uint8_t state{CMT2300A_STA_IDLE};
  bool dead{false};  // SPI reads 0xFF, writes are lost
  int refuse_tx{0};  // ignore this many go_tx commands
  int refuse_rx{0};
  bool hung{false};    // ignores go_tx and go_rx until it is reset
  int bank_errors{0};  // frequency changed while the PLL ran
  uint32_t resets{0};
  int rssi_dbm{-110};

  uint8_t read(uint8_t addr) const {
    if (this->dead)
      return 0xFF;
    if (addr == CMT2300A_CUS_MODE_STA)
      return (this->regs[addr] & 0xF0) | this->state;
    if (addr == CMT2300A_CUS_RSSI_DBM)
      return static_cast<uint8_t>(this->rssi_dbm + 128);
    return this->regs[addr];
  }
  void write(uint8_t addr, uint8_t value) {
    if (this->dead)
      return;
    if (addr == 0x7F && value == 0xFF) {
      this->brown_out();
      this->resets++;
      this->hung = false;
      return;
    }
    if (addr == CMT2300A_CUS_MODE_CTL) {
      if (this->hung && (value == CMT2300A_GO_TX || value == CMT2300A_GO_RX)) {
        // not done
      } else if (value == CMT2300A_GO_TX && this->refuse_tx > 0) {
        this->refuse_tx--;
      } else if (value == CMT2300A_GO_RX && this->refuse_rx > 0) {
        this->refuse_rx--;
      } else {
        this->go_(value);
      }
      return;
    }
    if (addr >= CMT2300A_FREQUENCY_BANK_ADDR && addr < CMT2300A_DATA_RATE_BANK_ADDR &&
        (this->state == CMT2300A_STA_RX || this->state == CMT2300A_STA_TX))
      this->bank_errors++;
    this->regs[addr] = value;
  }
  void brown_out() {
    std::memset(this->regs, 0, sizeof(this->regs));
    this->state = CMT2300A_STA_IDLE;
  }

  /// What the frequency bank means, by AN199 read backwards.
  double rx_mhz() const { return this->lo_mhz_(0) - 26.0 / 92; }
  double tx_mhz() const { return this->lo_mhz_(4); }

 protected:
  void go_(uint8_t command) {
    switch (command) {
      case CMT2300A_GO_STBY:
        this->state = CMT2300A_STA_STBY;
        break;
      case CMT2300A_GO_SLEEP:
        this->state = CMT2300A_STA_SLEEP;
        break;
      case CMT2300A_GO_RX:
        this->state = CMT2300A_STA_RX;
        break;
      case CMT2300A_GO_TX:
        this->state = CMT2300A_STA_TX;
        break;
      default:
        break;
    }
  }
  double lo_mhz_(int half) const {
    const uint8_t *bank = this->regs + CMT2300A_FREQUENCY_BANK_ADDR;
    static const double DIVIDER[] = {2, 4, 8, 12, 0, 6, 0, 0};
    const double divider = DIVIDER[(bank[3] >> 4) & 7];
    const uint32_t k = ((bank[half + 3] & 0x0F) << 16) | (bank[half + 2] << 8) | bank[half + 1];
    return (bank[half] + k / 1048576.0) * 26.0 / divider;
  }
};

// Time, the air and the wiring between chip and MCU.
struct World {
  FakeChip chip;
  uint64_t now{1000000};
  // A remote whose button is held from `press_at` on, `repeats` frames long.
  Timings code;
  uint64_t press_at{0}, press_end{0};
  uint32_t gap_us{6042};
  double remote_mhz{433.92};
  bool noise{false};
  // Another sender, louder than the remote.
  uint64_t jam_at{0}, jam_end{0};
  bool jammed() const { return this->now >= this->jam_at && this->now < this->jam_end; }
  void jam(uint32_t in_ms, uint32_t ms) {
    this->jam_at = this->now + in_ms * 1000;
    this->jam_end = this->jam_at + ms * 1000;
  }
  // How long the chip shows the strength of a carrier that is gone.
  uint32_t rssi_hold_us{0};
  uint64_t carrier_at{0};
  // How long the chip gives noise when a remote starts, and how strong the remote is.
  uint32_t deaf_us{0};
  int remote_dbm{-50};

  bool rx_level{false};
  bool tx_level{false};
  bool tx_output{false};
  std::vector<std::pair<uint64_t, bool>> tx_edges;
  uint8_t tx_regs[128]{};  // at the first of them

  void (*handler)(void *){nullptr};
  void *handler_arg{nullptr};
  int locks{0};
  bool pending{false}, in_interrupt{false};
  uint64_t locked_at{0}, longest_lock{0};
  // The clock of LibreTiny's Beken targets: ticks of 2 ms that come while interrupts
  // are off are lost, all but one, until the SDK corrects its count in one step.
  bool beken_clock{false};
  uint64_t lag{0}, corrected_at{0};
  uint32_t correct_after{2500};
  // WiFi takes the CPU for this long, every 1.5 ms while interrupts are on.
  uint32_t wifi_us{0};
  uint64_t wifi_at{0};
  uint64_t clock() {
    if (this->locks == 0 && this->now >= this->corrected_at)
      this->lag = 0;
    return this->now - this->lag;
  }

  size_t noise_at{0};
  uint64_t noise_until{0};
  bool noise_level{false};

  std::vector<std::string> log;
  bool print{false};

  uint32_t frame_us() const {
    uint32_t sum = this->gap_us;
    for (int32_t t : this->code)
      sum += std::abs(t);
    return sum;
  }
  /// `frames` need not be whole: the remote stops where the button is released.
  void press(double frames) {
    this->press_at = this->now;
    this->press_end = this->now + static_cast<uint64_t>(frames * this->frame_us());
  }
  bool in_tune() const { return std::abs(this->chip.rx_mhz() - this->remote_mhz) < 0.17; }

  void advance(uint64_t us) {
    if (this->in_interrupt)
      return;
    const uint64_t end = this->now + us;
    while (true) {
      const uint64_t next = std::min(end, this->next_edge_());
      this->now = next;
      this->update_();
      if (next == end)
        return;
    }
  }
  void lock() {
    if (this->locks++ == 0)
      this->locked_at = this->now;
  }
  void unlock() {
    if (this->locks == 1) {
      const uint64_t off = this->now - this->locked_at;
      this->longest_lock = std::max(this->longest_lock, off);
      if (this->beken_clock && off >= 4000) {
        this->lag += off / 2000 * 2000 - 2000;
        this->corrected_at = this->now + this->correct_after;
      }
    }
    if (--this->locks == 0 && this->pending) {
      this->pending = false;
      this->interrupt_();
    }
  }

 protected:
  // The remote's carrier now, and when it changes next.
  bool carrier_(uint64_t &next) const {
    if (this->now >= this->press_end || this->code.empty()) {
      next = UINT64_MAX;
      return false;
    }
    const uint64_t since = (this->now - this->press_at) % this->frame_us();
    uint64_t at = 0;
    for (int32_t t : this->code) {
      at += std::abs(t);
      if (since < at) {
        next = this->now + (at - since);
        return t > 0;
      }
    }
    next = this->now + (at + this->gap_us - since);
    return false;
  }
  uint64_t next_edge_() const {
    uint64_t next;
    this->carrier_(next);
    if (this->noise)
      next = std::min(next, std::max(this->noise_until, this->now + 1));
    if (this->jam_end > this->now)
      next = std::min(next, this->jammed() ? this->now + 250 - this->now % 250 : this->jam_at);
    return next;
  }
  void update_() {
    if (this->noise && this->now >= this->noise_until) {
      const int32_t t = REAL_NOISE[this->noise_at];
      this->noise_at = (this->noise_at + 1) % (sizeof(REAL_NOISE) / sizeof(REAL_NOISE[0]));
      this->noise_until = this->now + std::max(1, std::abs(t));
      this->noise_level = t > 0;
    }
    uint64_t next;
    bool carrier = this->carrier_(next);
    bool heard = this->in_tune() && this->now < this->press_end + 90000 && this->press_end != 0 &&
                 this->now >= this->press_at + this->deaf_us;
    if (this->jammed()) {
      uint64_t x = this->now / 250 * 0x9E3779B97F4A7C15ull;
      x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
      carrier = ((x ^ (x >> 27)) >> 20 & 1) != 0;
      heard = true;
    }
    // Flat inside the receive filter, 0.4 dB less for every kHz outside.
    const double off_khz = std::abs(this->chip.rx_mhz() - this->remote_mhz) * 1000;
    const int floor = -110 + static_cast<int>(this->now / 1000 % 5);
    const int strength = this->remote_dbm - static_cast<int>(std::max(0.0, off_khz - 100) * 0.4);
    if (carrier)
      this->carrier_at = this->now;
    const bool shown = carrier || (this->carrier_at != 0 && this->now < this->carrier_at + this->rssi_hold_us);
    this->chip.rssi_dbm = shown ? std::max(strength, floor) : floor;
    const bool receiving = this->chip.state == CMT2300A_STA_RX && !this->chip.dead;
    const bool level = receiving && (heard ? carrier : this->noise && this->noise_level);
    if (level == this->rx_level)
      return;
    this->rx_level = level;
    if (this->handler == nullptr)
      return;
    if (this->locks > 0) {
      this->pending = true;
    } else {
      this->interrupt_();
    }
  }
  void interrupt_() {
    if (this->handler == nullptr)
      return;
    this->in_interrupt = true;
    this->handler(this->handler_arg);
    this->in_interrupt = false;
  }
};

static World *world = nullptr;

void host_log(char level, const char *format, ...) {
  char text[512];
  va_list args;
  va_start(args, format);
  std::vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  if (level == 'V')
    return;  // off by default in ESPHome too
  world->log.push_back(std::string(1, level) + " " + text);
  if (world->print)
    std::printf("    [%c] %s\n", level, text);
}

uint8_t tuya_sclk, tuya_mosi, tuya_csb, tuya_fcsb;
extern "C" {
uint32_t millis() { return static_cast<uint32_t>(world->clock() / 1000); }
void delay(uint32_t ms) { world->advance(ms * 1000ull); }
void delayMicroseconds(uint32_t us) { world->advance(us); }
void CMT2300A_InitGpio(void) {}
uint8_t CMT2300A_ReadReg(uint8_t addr) {
  world->advance(60);
  return world->chip.read(addr);
}
void CMT2300A_WriteReg(uint8_t addr, uint8_t dat) {
  world->advance(60);
  world->chip.write(addr, dat);
  world->advance(0);
}
}

namespace esphome {
Application App;
void Application::feed_wdt() {}
uint32_t millis() { return ::millis(); }
uint32_t micros() {
  if (world->wifi_us > 0 && world->locks == 0 && world->now >= world->wifi_at) {
    world->wifi_at = world->now + world->wifi_us + 1500;
    world->advance(world->wifi_us);
  }
  world->advance(1);
  return static_cast<uint32_t>(world->clock());
}
bool ISRInternalGPIOPin::digital_read() { return this->pin_ == RX_PIN && world->rx_level; }
bool InternalGPIOPin::digital_read() { return this->pin_ == RX_PIN && world->rx_level; }
void InternalGPIOPin::pin_mode(gpio::Flags flags) {
  if (this->pin_ == TX_PIN)
    world->tx_output = (flags & gpio::FLAG_OUTPUT) != 0;
}
void InternalGPIOPin::digital_write(bool value) {
  if (this->pin_ != TX_PIN)
    return;
  if (value != world->tx_level && world->tx_output && world->chip.state == CMT2300A_STA_TX) {
    if (world->tx_edges.empty())
      std::memcpy(world->tx_regs, world->chip.regs, sizeof(world->tx_regs));
    world->tx_edges.emplace_back(world->now, value);
  }
  world->tx_level = value;
}
void InternalGPIOPin::attach_(void (*func)(void *), void *arg) const {
  world->handler = func;
  world->handler_arg = arg;
}
InterruptLock::InterruptLock() { world->lock(); }
InterruptLock::~InterruptLock() { world->unlock(); }
}  // namespace esphome

// The driver is C, without the warnings this test is built with.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
extern "C" {
#include "cmt2300a.c"
#include "radio.c"
}
#pragma GCC diagnostic pop
#include "tuya_rf_libretiny.cpp"

using esphome::InternalGPIOPin;
using esphome::tuya_rf::TuyaRfComponent;

// Bits of a fan remote, as in tuya.yaml.
static const Timings CODE = [] {
  Timings code;
  for (const char *bit = "110000000100101101010110100100110"; *bit; bit++) {
    code.push_back(*bit == '1' ? 1105 : 380);
    code.push_back(*bit == '1' ? -380 : -1105);
  }
  code.pop_back();
  return code;
}();

struct Device : World {
  InternalGPIOPin sclk{14}, mosi{16}, csb{6}, fcsb{26}, tx{TX_PIN}, rx{RX_PIN};
  TuyaRfComponent rf{&sclk, &mosi, &csb, &fcsb, &tx, &rx};
  double configured{433.92};
  bool receiver{true};

  explicit Device(bool receiver_on = true, uint64_t start = 1000000) {
    world = this;
    this->now = start;
    this->code = CODE;
    this->receiver = receiver_on;
    this->rf.set_buffer_size(1000);
    this->rf.set_receiver_disabled(!receiver_on);
  }
  void begin() {
    this->rf.setup();
    this->run(20);
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      this->rf.loop();
      this->advance(1000);
    }
  }
  bool logged(const char *text) const {
    for (const std::string &line : this->log) {
      if (line.find(text) != std::string::npos)
        return true;
    }
    return false;
  }
  /// What every operation has to leave behind.
  bool settled() const {
    const uint8_t want = this->receiver ? CMT2300A_STA_RX : CMT2300A_STA_STBY;
    return this->chip.state == want && this->chip.bank_errors == 0 && !this->tx_output &&
           (!this->receiver || std::abs(this->chip.rx_mhz() - this->configured) < 0.0005);
  }
  bool got_code(size_t index = 0) const {
    if (this->rf.received.size() <= index)
      return false;
    const Timings &got = this->rf.received[index];
    if (got.size() != this->code.size() + 2 || got.front() >= 0 || got.back() != -50000)
      return false;
    for (size_t i = 0; i < this->code.size(); i++) {
      if (std::abs(got[i + 1] - this->code[i]) > 40)
        return false;
    }
    return true;
  }
};

static void test_press() {
  Device d;
  d.begin();
  CHECK(d.settled());
  d.noise = true;
  d.run(500);
  d.press(7);
  const uint64_t pressed = d.now;
  while (d.rf.received.empty() && d.now < d.press_end)
    d.run(1);
  CHECK(d.got_code());
  CHECK(d.now - pressed < 200000);  // while the button is still held
  d.run(1500);
  CHECK(d.rf.received.size() == 1);  // once for the whole press
  CHECK(d.logged("equal frames, 433.92 MHz, -50 dBm"));
  // The next presses are new ones, also six quick taps.
  for (size_t tap = 1; tap <= 6; tap++) {
    d.press(3);
    d.run(d.frame_us() * 3 / 1000 + 130);
    CHECK(d.rf.received.size() == tap + 1 && d.got_code(tap));
  }
}

// The radio gives noise for most of the first frame of a tap, the second is all there is.
static void test_short_tap() {
  for (int dbm : {-50, -98}) {
    uint32_t right = 0;
    for (uint32_t wait = 300; wait < 400; wait += 5) {
      Device d;
      d.begin();
      d.noise = true;
      d.remote_dbm = dbm;
      d.deaf_us = d.frame_us() * 7 / 10;
      d.run(wait);
      d.press(2);
      d.run(500);
      CHECK(d.rf.received.empty() || (d.rf.received.size() == 1 && d.got_code() && d.logged("from a single frame")));
      right += d.rf.received.size();
    }
    CHECK(dbm == -50 ? right >= 18 : right == 0);  // of 20
  }
}

// Taps released anywhere: the code, or nothing. Never a part of it.
static void test_released_anywhere() {
  uint32_t right = 0, nothing = 0;
  for (int hundredths = 5; hundredths < 400; hundredths += 5) {
    Device d;
    d.begin();
    d.noise = true;
    d.run(300);
    d.press(hundredths / 100.0);
    d.run(700);
    CHECK(d.rf.received.size() <= 1);
    if (d.rf.received.empty()) {
      nothing++;
      CHECK(hundredths < 300);
    } else {
      right++;
      CHECK(d.got_code());
    }
  }
  CHECK(right >= 35 && nothing >= 35);  // 40 of the 79 are two frames or longer
}

// Something strong without a code in it is reported, noise and codes are not.
static void test_unheard() {
  Device d;
  d.begin();
  d.noise = true;
  d.run(12000);
  CHECK(!d.logged("no code in it"));
  d.press(10);
  d.run(12000);
  CHECK(!d.logged("no code in it"));
  d.code = {400, -400, 400, -400, 400};  // too short for a code
  d.press(100);
  d.run(12000);
  CHECK(d.logged("dB above the noise was heard, but no code in it"));
}

// A weak remote and min_snr: said so, once a minute at most.
static void test_min_snr() {
  Device d;
  d.rf.set_min_snr(70);  // the remote stands about 57 dB above the noise
  d.begin();
  d.noise = true;
  d.run(500);
  for (int press = 0; press < 5; press++) {
    d.press(7);
    d.run(1500);
  }
  CHECK(d.rf.received.empty());
  size_t said = 0;
  for (const std::string &line : d.log)
    said += line.find("I Code ignored") == 0;
  CHECK(said == 1);
}

// A weather sensor drowns a held button for 0.64 s: still one press. The next press is
// a new one, also when the sensor sent just before it.
static void test_disturbed_press() {
  for (uint32_t at = 300; at < 1300; at += 70) {
    Device d;
    d.begin();
    d.noise = true;
    d.run(500);
    d.press(60);
    d.jam(at, 640);
    d.run(4000);
    CHECK(d.rf.received.size() == 1 && d.got_code());
    d.press(7);
    d.run(1500);
    CHECK(d.rf.received.size() == 2);
    d.jam(100, 640);
    d.run(800);
    d.press(7);
    d.run(1000);
    CHECK(d.rf.received.size() == 3 && d.got_code(2));
  }
  // Something that never stops sending doesn't keep a press open for ever.
  Device d;
  d.begin();
  d.run(500);
  d.press(5);
  d.jam(200, 3000);
  d.run(3000);
  d.press(10);
  d.run(1000);
  CHECK(d.rf.received.size() == 2 && d.got_code(1));
}

static void test_noise() {
  Device d;
  d.begin();
  d.noise = true;
  d.run(60000);
  CHECK(d.rf.received.empty());
  CHECK(d.settled());
}

// The clock wraps in the middle of a press.
static void test_clock_wrap() {
  Device d(true, (1ull << 32) - 1100000);
  d.begin();
  d.run(970);
  d.press(7);
  CHECK(d.press_at < (1ull << 32) && d.press_end > (1ull << 32));
  d.run(1000);
  CHECK(d.rf.received.size() == 1 && d.got_code());
}

// Issue 6 upstream: a code came out every time the receiver was started, put
// together from what the buffer held from before.
static void test_restart_has_no_ghost() {
  for (uint32_t stop_after = 20; stop_after < 420; stop_after += 23) {
    Device d;
    d.begin();
    d.noise = true;
    d.press(7);
    d.run(stop_after);
    d.press_end = 0;  // the remote is gone when the receiver comes back
    const size_t before = d.rf.received.size();
    d.rf.turn_off_receiver();
    d.receiver = false;
    d.run(5);
    CHECK(d.settled());
    d.run(300);
    d.rf.turn_on_receiver();
    d.receiver = true;
    d.run(2000);
    CHECK(d.rf.received.size() == before);
    CHECK(d.settled());
  }
}

// An automation answers a code with a send, while the button is held for 4 s: once.
static void test_send_from_automation() {
  for (uint32_t repeats : {1u, 5u}) {
    Device d;
    d.begin();
    d.noise = true;
    d.run(500);
    d.rf.on_code = [&] { d.rf.transmit({380, -1105, 1105, -380, 380}, repeats, 40000); };
    d.press(73);
    d.run(5000);
    CHECK(d.rf.received.size() == 1);
    CHECK(d.settled());
    d.press(7);  // pressed again: once more
    d.run(1500);
    CHECK(d.rf.received.size() == 2 && d.got_code(1));
  }
  // Setting the frequency it has does not start over either.
  Device same;
  same.begin();
  same.rf.on_code = [&] { same.rf.set_frequency(433920000); };
  same.press(40);
  same.run(3000);
  CHECK(same.rf.received.size() == 1);
}

// One frame before a change of frequency and one after it are not two equal ones.
static void test_retune_starts_over() {
  Device d;
  d.begin();
  d.run(300);
  d.press(1);
  d.run(d.frame_us() / 1000 + 2);
  d.rf.set_frequency(315000000);
  d.configured = 315.0;
  d.remote_mhz = 315.0;
  d.press(1);
  d.run(1000);
  CHECK(d.rf.received.empty());
  CHECK(d.settled());
}

static Timings sent(const Device &d) {
  Timings out;
  for (size_t i = 0; i + 1 < d.tx_edges.size(); i++) {
    const int32_t length = d.tx_edges[i + 1].first - d.tx_edges[i].first;
    out.push_back(d.tx_edges[i].second ? length : -length);
  }
  return out;
}

static bool close_to(const Timings &got, const Timings &want) {
  if (got.size() != want.size())
    return false;
  for (size_t i = 0; i < got.size(); i++) {
    if (std::abs(got[i] - want[i]) > 5)
      return false;
  }
  return true;
}

static void test_send() {
  for (bool receiver_on : {true, false}) {
    Device d(receiver_on);
    d.begin();
    d.rf.transmit(CODE, 1, 0);
    CHECK(close_to(sent(d), CODE));
    CHECK(std::abs(d.chip.tx_mhz() - 433.92) < 0.0005);
    CHECK(d.settled());
    CHECK(!d.rf.status_has_warning());
    CHECK(d.rf.received.empty());
  }
}

// The quick start of the README: what the log shows of a received code, sent again as
// it says, is the remote's own signal to another receiver.
static void test_learn_and_replay() {
  Device learn;
  learn.begin();
  learn.press(7);
  learn.run(1000);
  CHECK(learn.got_code());
  // ESPHome's raw dumper leaves out the last timing, the synthetic end gap.
  Timings copied = learn.rf.received.at(0);
  CHECK(copied.back() == -50000);
  copied.pop_back();

  Device hub;
  hub.begin();
  hub.rf.transmit(copied, 7, 0);
  const Timings air = sent(hub);
  CHECK(air.size() == 7 * copied.size() - 1);
  std::vector<int32_t> ring(1000);
  esphome::tuya_rf::receive::EdgeRecorder recorder;
  recorder.set_buffer(ring.data(), ring.size());
  recorder.reset(0, false);
  esphome::tuya_rf::receive::CodeDecoder decoder;
  uint32_t now = 1000, codes = 0;
  for (int32_t timing : air) {
    recorder.edge(now, timing > 0);
    now += std::abs(timing);
    int32_t recorded;
    while (recorder.pop(recorded))
      codes += decoder.feed(recorded);
  }
  CHECK(codes == 1);
  Timings again = decoder.code();
  CHECK(again.size() == copied.size() + 1);
  for (size_t i = 0; i < copied.size() && i < again.size(); i++)
    CHECK(std::abs(again[i] - copied[i]) <= 60);
}

// Interrupts are off from just before the first mark of a frame to its last, not in the
// rest of a pause. And the pauses are as long as asked, whenever the clock jumps and
// whatever WiFi does meanwhile. Only when it is busy for 2 ms at a time they get longer.
static void test_send_pauses() {
  const Timings code = {-6042, 380, -1105, 1105, -380, 1105, -380, 1105, -380, 1105, -3000};
  const uint32_t marks_us = 380 + 1105 + 4 * 1105 + 3 * 380;
  for (uint32_t wait : {0u, 8000u}) {
    for (uint32_t correct_after = 100; correct_after < 20000; correct_after += 700) {
      const uint32_t wifi = (const uint32_t[]) {0, 300, 900, 2600}[correct_after / 100 % 4];
      Device d;
      d.wifi_us = wifi;
      d.beken_clock = true;
      d.correct_after = correct_after;
      d.begin();
      d.longest_lock = 0;
      d.rf.transmit(code, 5, wait);
      const Timings air = sent(d);
      CHECK(air.size() == 5 * 10 - 1);
      for (size_t i = 0; i < air.size(); i++) {
        const bool pause = i % 10 == 9;
        const int32_t want = pause ? -static_cast<int32_t>(3000 + wait + 6042) : code[i % 10 + 1];
        CHECK(std::abs(air[i] - want) <= 5 || (pause && wifi > 2000 && air[i] < want && air[i] > want - 17000));
      }
      CHECK(d.longest_lock < marks_us + 1100);
      CHECK(d.settled());
    }
  }
  // Nothing but spaces: nothing is sent, and it ends.
  Device silent;
  silent.begin();
  silent.rf.transmit({-6042, -1000}, 2, 0);
  CHECK(silent.tx_edges.empty() && silent.settled());
}

// Going from receiving to sending and back leaves the chip as a reset and a full setup
// would, only sooner. A chip that lost its registers still gets the full setup.
static bool same_registers(const uint8_t *a, const uint8_t *b) {
  bool same = true;
  for (int addr = 0; addr <= CMT2300A_CUS_FIFO_CTL; addr++) {
    if (addr == CMT2300A_CUS_MODE_CTL || a[addr] == b[addr])
      continue;
    std::printf("register 0x%02X: 0x%02X and 0x%02X\n", addr, a[addr], b[addr]);
    same = false;
  }
  return same;
}

static void test_switch_without_reset() {
  Device fresh;
  fresh.begin();
  uint8_t rx_regs[128];
  std::memcpy(rx_regs, fresh.chip.regs, sizeof(rx_regs));
  fresh.chip.brown_out();
  fresh.rf.transmit(CODE, 1, 0);
  CHECK(fresh.chip.resets == 2);
  CHECK(close_to(sent(fresh), CODE) && fresh.settled());

  Device quick;
  quick.begin();
  for (int i = 0; i < 3; i++) {
    const uint64_t asked = quick.now;
    quick.tx_edges.clear();
    quick.rf.transmit(CODE, 1, 0);
    CHECK(close_to(sent(quick), CODE) && quick.settled());
    CHECK(quick.tx_edges.at(0).first - asked < 12000);
    CHECK(same_registers(quick.tx_regs, fresh.tx_regs));
    CHECK(same_registers(quick.chip.regs, rx_regs));
  }
  CHECK(quick.chip.resets == 1);

  // Bandwidth and short pulses: the receiver only, the rest as captured.
  Device wide;
  wide.rf.set_bandwidth(200);
  wide.rf.set_short_pulses(true);
  wide.begin();
  CHECK(rx_regs[0x22] == 0x90 && rx_regs[0x20] == 0x32 && fresh.tx_regs[0x22] == 0x80);
  CHECK(wide.chip.regs[0x22] == 0xA0 && wide.chip.regs[0x20] == 0x54 && wide.chip.regs[0x30] == 0x07);
  wide.rf.transmit(CODE, 1, 0);
  CHECK(same_registers(wide.tx_regs, fresh.tx_regs) && wide.chip.regs[0x22] == 0xA0);

  // Other values for the receiver: in rx, not in tx, and still there after a reset.
  Device tuned;
  tuned.begin();
  CHECK(tuned.rf.set_radio_register(0x23, 0xCC) && !tuned.rf.set_radio_register(0x18, 1));
  CHECK(tuned.chip.regs[0x23] == 0xCC && tuned.settled());
  tuned.rf.transmit(CODE, 1, 0);
  CHECK(same_registers(tuned.tx_regs, fresh.tx_regs) && tuned.chip.regs[0x23] == 0xCC);
  tuned.chip.brown_out();
  tuned.run(6000);
  CHECK(tuned.chip.regs[0x23] == 0xCC && tuned.settled());
  CHECK(tuned.rf.set_radio_register(0x23, 0xDD) && same_registers(tuned.chip.regs, rx_regs));

  // The frequency may have changed since the chip was used last.
  Device off(false);
  off.begin();
  off.rf.transmit(CODE, 1, 0);
  off.rf.set_frequency(315000000);
  off.rf.transmit(CODE, 1, 0);
  CHECK(off.chip.resets == 1 && std::abs(off.chip.tx_mhz() - 315.0) < 0.0005);
  off.rf.set_frequency(433920000);
  off.rf.turn_on_receiver();
  off.receiver = true;
  CHECK(off.chip.resets == 1 && off.settled());

  // One that needs a reset gets it, on the way to sending and on the way back.
  Device hung_tx;
  hung_tx.begin();
  hung_tx.chip.hung = true;
  hung_tx.rf.transmit(CODE, 1, 0);
  CHECK(close_to(sent(hung_tx), CODE) && hung_tx.chip.resets == 2 && hung_tx.settled());
  Device hung_rx(false);
  hung_rx.begin();
  hung_rx.rf.transmit(CODE, 1, 0);
  hung_rx.chip.hung = true;
  hung_rx.rf.turn_on_receiver();
  hung_rx.receiver = true;
  CHECK(hung_rx.chip.resets == 2 && hung_rx.settled() && !hung_rx.rf.status_has_warning());

  // One that stopped receiving is not trusted, even with its registers in place.
  Device stuck;
  stuck.begin();
  stuck.chip.state = CMT2300A_STA_STBY;
  stuck.run(6000);
  CHECK(stuck.chip.resets == 2 && stuck.settled());
}

// A send waits until another remote is done, wherever in its frame it is asked for.
static void test_wait_for_quiet() {
  for (uint32_t gap : {6042u, 10900u}) {
    for (uint32_t into_ms = 10; into_ms < 130; into_ms += 7) {
      Device d;
      d.gap_us = gap;
      d.begin();
      d.noise = true;
      d.run(400);
      d.press(3);
      d.run(into_ms);
      CHECK(d.now < d.press_end);
      d.rf.transmit(CODE, 1, 0);
      CHECK(d.tx_edges.at(0).first > d.press_end - gap);
      CHECK(d.tx_edges.at(0).first < d.press_end + 40000);
      CHECK(d.settled());
    }
  }
  // Not for ever, not when told not to, and not for noise.
  for (uint32_t most : {200u, 50u, 0u}) {
    Device held;
    held.rf.set_wait_for_quiet(most);
    held.begin();
    held.noise = true;
    held.run(400);
    held.press(100);
    held.run(20);
    const uint64_t asked = held.now;
    held.rf.transmit(CODE, 1, 0);
    const uint64_t took = held.tx_edges.at(0).first - asked;
    CHECK(took >= most * 1000 && took < most * 1000 + 12000);
    CHECK(held.logged("Another remote is still sending") == (most > 0));
    CHECK(held.settled());
  }
  Device alone;
  alone.begin();
  alone.noise = true;
  alone.run(400);
  const uint64_t asked = alone.now;
  alone.rf.transmit(CODE, 1, 0);
  CHECK(alone.tx_edges.at(0).first - asked < 12000);
}

static void test_send_failures() {
  // Refused once: the second try sends it.
  Device once;
  once.begin();
  once.chip.refuse_tx = 1;
  once.rf.transmit(CODE, 1, 0);
  CHECK(close_to(sent(once), CODE));
  CHECK(once.settled());

  // Refused for good: said so, and still receiving.
  Device never;
  never.begin();
  never.chip.refuse_tx = 100;
  never.rf.transmit(CODE, 1, 0);
  CHECK(never.tx_edges.empty());
  CHECK(never.rf.status_has_warning());
  CHECK(never.settled());
  never.run(50);
  never.press(7);
  never.run(1000);
  CHECK(never.got_code());
}

static void test_radio_recovers() {
  // Lost its registers while receiving.
  Device d;
  d.begin();
  d.run(1000);
  d.chip.brown_out();
  d.run(6000);
  CHECK(d.settled());
  CHECK(d.logged("not receiving any more"));
  d.press(7);
  d.run(1000);
  CHECK(d.got_code());

  // Lost them in the middle of a press, when no edge comes any more to end it.
  for (uint32_t into : {30, 120, 300}) {
    Device pressed;
    pressed.begin();
    pressed.press(7);
    pressed.run(into);
    pressed.chip.brown_out();
    pressed.run(6000);
    CHECK(pressed.settled());
  }

  // Gone for a while: it is tried again, not every loop.
  Device gone;
  gone.begin();
  gone.chip.dead = true;
  gone.run(30000);
  CHECK(gone.rf.status_has_warning());
  const uint32_t resets = gone.chip.resets;
  gone.chip.dead = false;
  gone.chip.brown_out();
  gone.run(70000);
  CHECK(gone.settled());
  CHECK(!gone.rf.status_has_warning());
  CHECK(gone.chip.resets - resets < 5);

  CHECK(gone.logged("working again"));

  // Nobody is promised a next try that never comes, and one message is enough.
  Device off(false);
  off.begin();
  off.log.clear();
  off.chip.dead = true;
  off.rf.find_frequency(433000000, 434800000, 100000, 3000, true);
  off.run(100);
  CHECK(off.log.size() == 1 && off.logged("does not answer") && !off.logged("Next try"));

  // Not there at boot: ESPHome does not run loop() then. Nothing is promised, nothing
  // started, whatever is pressed.
  Device missing;
  missing.chip.dead = true;
  missing.rf.setup();
  CHECK(missing.rf.is_failed());
  missing.chip.dead = false;
  missing.log.clear();
  missing.rf.turn_on_receiver();
  missing.rf.turn_off_receiver();
  missing.rf.find_frequency(433000000, 434800000, 100000, 3000, true);
  missing.rf.transmit(CODE, 1, 0);
  CHECK(!missing.rf.set_frequency(315000000));
  CHECK(missing.log.size() == 5 && missing.handler == nullptr && missing.chip.resets == 0);
  for (const std::string &line : missing.log)
    CHECK(line.find("No radio was found when the device started") != std::string::npos);

  // A healthy one is left alone.
  Device healthy;
  healthy.begin();
  const uint32_t started = healthy.chip.resets;
  healthy.noise = true;
  healthy.run(30000);
  CHECK(healthy.chip.resets == started);
}

static void test_find_frequency() {
  for (double mhz : {433.42, 433.92, 434.30}) {
    for (bool receiver_on : {true, false}) {
      Device d(receiver_on);
      d.begin();
      d.noise = true;
      d.remote_mhz = mhz;
      d.press(1000);
      d.rf.find_frequency(433000000, 434800000, 100000, 3000, true);
      d.run(3600);
      CHECK(d.logged("Remote heard at"));
      CHECK(d.logged("The receiver is off") == !receiver_on);
      const double off = std::abs(d.chip.rx_mhz() - mhz);
      d.configured = d.chip.rx_mhz();
      CHECK(!receiver_on || off < 0.06);
      CHECK(d.settled());
      if (receiver_on) {
        d.press_end = d.now;
        d.run(1000);
        d.rf.received.clear();
        d.press(7);
        d.run(1000);
        CHECK(d.got_code());
      }
    }
  }
  // Only looking: the frequency stays.
  Device look;
  look.begin();
  look.remote_mhz = 433.42;
  look.press(1000);
  look.rf.find_frequency(433000000, 434800000, 100000, 3000, false);
  look.run(3600);
  CHECK(look.logged("Remote heard at"));
  CHECK(look.settled());
  // Its button still held after the search: that is a remote, not the noise there.
  Device held;
  held.rssi_hold_us = 20000;
  held.begin();
  held.noise = true;
  held.run(300);
  held.press(1000);
  held.rf.find_frequency(433000000, 434800000, 100000, 3000, true);
  held.run(8000);
  held.log.clear();
  held.rf.transmit(CODE, 1, 0);
  CHECK(held.logged("Another remote is still sending"));
  // Held for 3.3 s of 8, whenever that is.
  for (uint32_t late = 0; late <= 4500; late += 300) {
    Device early;
    early.begin();
    early.noise = true;
    early.remote_mhz = 433.72;
    early.rf.find_frequency(433000000, 434800000, 100000, 8000, true);
    early.run(late);
    early.press(3300000.0 / early.frame_us());
    early.run(8500 - late);
    early.configured = early.chip.rx_mhz();
    CHECK(early.logged("Remote heard at") && std::abs(early.configured - 433.72) < 0.06);
    CHECK(early.settled());
  }
  // A sensor that sends for 0.64 s, now and then, is not the remote.
  for (uint32_t late = 0; late < 2000; late += 90) {
    Device sensor;
    sensor.begin();
    sensor.noise = true;
    sensor.remote_mhz = 433.72;
    sensor.rf.find_frequency(433000000, 434800000, 100000, 8000, true);
    for (int i = 0; i < 2; i++) {
      sensor.run(late + 100);
      sensor.press(640000.0 / sensor.frame_us());
      sensor.run(4000 - late);
    }
    sensor.run(500);
    CHECK(sensor.logged("No remote heard"));
    CHECK(sensor.settled());
  }
  // Nobody there: said so, nothing changed.
  Device none;
  none.begin();
  none.noise = true;
  none.rf.find_frequency(433000000, 434800000, 100000, 3000, true);
  none.run(3600);
  CHECK(none.logged("No remote heard"));
  CHECK(none.settled());
}

// Every order of four operations (12288), each at three points of the one before it.
// After each the radio does what the component was told last.
static int every_order(int part, int parts) {
  enum Op { SEND, FIND, TURN_ON, TURN_OFF, SET_FREQUENCY, BROWN_OUT, REFUSE_TX, PRESS, OPS };
  uint32_t heard = 0;
  int bad = 0;
  for (int all = part; all < OPS * OPS * OPS * OPS * 3; all += parts) {
    int rest = all;
    const uint32_t pause = (const uint32_t[]) {0, 7, 260}[rest % 3];
    rest /= 3;
    Device d;
    d.begin();
    d.noise = true;
    std::string name;
    d.remote_mhz = 315.0;  // heard after SET_FREQUENCY, never by the search
    size_t presses = 0;
    for (int step = 0; step < 4; step++) {
      const Op op = static_cast<Op>(rest % OPS);
      rest /= OPS;
      name += std::to_string(op);
      bool searching = false;
      switch (op) {
        case SEND:
          d.rf.transmit({380, -1105, 1105, -380, 380}, 1, 0);
          break;
        case FIND:
          d.rf.find_frequency(433000000, 434800000, 200000, 540, true);
          searching = true;
          break;
        case TURN_ON:
          d.rf.turn_on_receiver();
          d.receiver = true;
          break;
        case TURN_OFF:
          d.rf.turn_off_receiver();
          d.receiver = false;
          break;
        case SET_FREQUENCY:
          d.configured = d.configured == 433.92 ? 315.0 : 433.92;
          d.rf.set_frequency(static_cast<uint32_t>(std::lround(d.configured * 1e6)));
          break;
        case BROWN_OUT:
          d.chip.brown_out();
          searching = true;  // until it is noticed
          break;
        case REFUSE_TX:
          d.chip.refuse_tx = 3;  // at once, after a reset, and once more
          d.rf.transmit({380, -1105, 1105, -380, 380}, 1, 0);
          d.chip.refuse_tx = 0;
          break;
        case PRESS:
          d.press(3);
          presses++;
          searching = true;  // changes nothing by itself
          break;
        default:
          break;
      }
      // With the receiver off these two do not use the radio: one that lost its
      // registers is set up again by the next operation that does.
      const bool unused = !d.receiver && d.chip.state == CMT2300A_STA_IDLE && (op == TURN_OFF || op == SET_FREQUENCY);
      if (!searching && !unused && !d.settled()) {
        std::printf("FAIL after operations %s, pause %u ms: state %u, %.3f MHz\n", name.c_str(), pause, d.chip.state,
                    d.chip.rx_mhz());
        bad++;
      }
      d.run(pause);
    }
    // Any search or recovery comes to its end. A chip that lost its registers while
    // the receiver is off is found at the next use, not before.
    d.run(6500);
    const bool off_after_brown_out = !d.receiver && d.chip.state == CMT2300A_STA_IDLE;
    if (!off_after_brown_out && !d.settled()) {
      std::printf("FAIL at the end of operations %s, pause %u ms: state %u, %.3f MHz\n", name.c_str(), pause,
                  d.chip.state, d.chip.rx_mhz());
      bad++;
    }
    bool codes_good = d.rf.received.size() <= presses;
    for (size_t i = 0; i < d.rf.received.size(); i++)
      codes_good &= d.got_code(i);
    if (!codes_good) {
      std::printf("FAIL operations %s, pause %u ms: a code nobody sent\n", name.c_str(), pause);
      bad++;
    }
    heard += d.rf.received.size();
    if (bad > 5)
      break;
  }
  return bad + (heard == 0);  // some of the presses have to come through
}

// In several processes: under the sanitizers it takes a minute in one, and radio.c
// keeps its state in globals.
static void test_every_order() {
  static constexpr int PARTS = 8;
  std::fflush(stdout);
  for (int part = 0; part < PARTS; part++) {
    if (fork() == 0) {
      const int bad = every_order(part, PARTS);
      std::fflush(stdout);
      _exit(bad ? 1 : 0);
    }
  }
  for (int part = 0; part < PARTS; part++) {
    int status = 1;
    CHECK(wait(&status) > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0);
  }
}

// What the log shows: --demo.
static void demo() {
  Device d;
  d.begin();
  d.noise = true;
  d.run(2000);
  std::printf("The component's log on a simulated radio, so the levels are made up.\n\n  A button is pressed:\n");
  d.print = true;
  d.press(7);
  d.run(1500);
  std::printf("    [I] Received Raw: ");
  for (size_t i = 0; i < 12; i++)
    std::printf("%d, ", d.rf.received.at(0)[i]);
  std::printf("...\n\n  Looking for a remote that sends on 433.42 MHz, in steps of 0.1 MHz:\n");
  d.remote_mhz = 433.42;
  d.press(1000);
  d.rf.find_frequency(433000000, 434800000, 100000, 8000, true);
  d.run(8100);
  d.press_end = d.now;
  d.run(500);
  std::printf("\n  The radio loses its supply for a moment:\n");
  d.chip.brown_out();
  d.run(6000);
}

int main(int argc, char **) {
  if (argc > 1) {
    demo();
    return 0;
  }
  test_press();
  test_short_tap();
  test_released_anywhere();
  test_unheard();
  test_min_snr();
  test_disturbed_press();
  test_noise();
  test_clock_wrap();
  test_restart_has_no_ghost();
  test_retune_starts_over();
  test_send_from_automation();
  test_send();
  test_learn_and_replay();
  test_send_pauses();
  test_switch_without_reset();
  test_wait_for_quiet();
  test_send_failures();
  test_radio_recovers();
  test_find_frequency();
  test_every_order();
  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("component: all checks passed\n");
  return 0;
}
