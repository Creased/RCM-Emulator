#pragma once

#include <cstdint>

// Shared by wired reports, Bluetooth input and factory stick calibration.
inline void joycon_pack_stick(uint8_t *out, uint16_t x, uint16_t y) {
  if (x > 4095) x = 4095;
  if (y > 4095) y = 4095;
  out[0] = (uint8_t)x;
  out[1] = (uint8_t)((x >> 8) | (y << 4));
  out[2] = (uint8_t)(y >> 4);
}

inline void joycon_pack_buttons(uint8_t *out, uint32_t buttons) {
  out[0] = (uint8_t)buttons;
  out[1] = (uint8_t)(buttons >> 8);
  out[2] = (uint8_t)(buttons >> 16);
}

// A button name is always qualified by its rail. The middle byte contains
// controls from both sides, and each side has its own SL and SR.
struct JoyConButton { const char *name; uint32_t mask; };
inline constexpr JoyConButton joycon_buttons[2][11] = {
  {{"DOWN", 1u << 16}, {"UP", 1u << 17}, {"RIGHT", 1u << 18}, {"LEFT", 1u << 19},
   {"SR", 1u << 20}, {"SL", 1u << 21}, {"L", 1u << 22}, {"ZL", 1u << 23},
   {"MINUS", 1u << 8}, {"LSTICK", 1u << 11}, {"CAPTURE", 1u << 13}},
  {{"Y", 1u << 0}, {"X", 1u << 1}, {"B", 1u << 2}, {"A", 1u << 3},
   {"SR", 1u << 4}, {"SL", 1u << 5}, {"R", 1u << 6}, {"ZR", 1u << 7},
   {"PLUS", 1u << 9}, {"RSTICK", 1u << 10}, {"HOME", 1u << 12}}
};
