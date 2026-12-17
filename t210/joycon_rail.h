#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>

// One wired controller. The left rail is UART-C and the right is UART-B.
// The physical controls survive a UART session reset and a console reboot.
struct JoyConRail {
  explicit JoyConRail(bool is_right = false) : right(is_right) {}

  bool right = false, attached = false;
  uint32_t buttons = 0;           // HID button word: right, shared, left
  uint16_t x = 2048, y = 2048;    // 12-bit stick, positive Y up
  uint8_t battery = 4;            // 0 (empty) through 4 (full)

  static constexpr std::size_t ReportSize = 49;
  using Frame = std::array<uint8_t, 12 + ReportSize>;
  struct Reply {
    uint64_t due_us = 0;
    Frame bytes{};
  };
  struct Transport {
    bool ready = false, connected = false;
    uint32_t baud = 1000000;
    uint8_t rate_ms = 15, charger = 0;
    bool imu = false, rumble = false;
    uint64_t last_byte_us = 0, last_hid_us = 0;
    Frame request{};
    std::size_t used = 0;
    std::deque<Reply> pending;
  } link;
};

void joycon_reset(JoyConRail &rail);
void joycon_set_attached(JoyConRail &rail, bool attached);
void joycon_tx(JoyConRail &rail, uint8_t byte, uint64_t now_us);
// The UART owns rx, including flushing already delivered bytes on a detach.
void joycon_tick(JoyConRail &rail, uint64_t now_us, std::deque<uint8_t> &rx);
