#pragma once
// Sign conventions of tuya_rf, kept free of ESPHome includes so they can be
// tested on the host (tests/test_polarity.cpp).
//
// remote_base convention: a positive timing is a mark (carrier on), a negative
// one a space (carrier off). Both directions must follow it, or codes encoded
// by remote_base (rc_switch, ...) go out inverted and dumps do not decode.

#include <cstdint>

namespace esphome {
namespace tuya_rf {
namespace polarity {

/// Transmit: whether the carrier is on for one remote_base timing.
inline bool tx_carrier_on(int32_t item) { return item > 0; }

/// Receive: whether the carrier is on for a level of rx_pin. The driver reads the
/// pin as it is; `inverted:` on it would swap marks and spaces.
inline bool rx_carrier_on(bool pin_level) { return pin_level; }

}  // namespace polarity
}  // namespace tuya_rf
}  // namespace esphome
