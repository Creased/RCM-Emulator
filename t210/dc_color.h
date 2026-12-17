#pragma once

#include <cstddef>
#include <cstdint>

// One display head. DC register indices are words relative to the head base.
// Fill with background(), blend the windows, then apply() to the opaque ARGB
// picture. A cached picture must also match this head's generation.
struct DcColor {
  uint64_t generation = 0;
  bool write(uint32_t index, uint32_t value);
  bool read(uint32_t index, uint32_t &value) const;
  uint32_t background() const;
  void apply(uint32_t *pixels, std::size_t count) const;

private:
  uint32_t bg = 0, control = 0, mask = 0;
  uint32_t write_addr[2]{}, read_cmd[2]{};
  int16_t matrix[3][3]{}; // signed S1.8, indexed by output then input (RGB)
  uint16_t lut1[3][256]{};
  uint8_t lut2[3][1024]{}; // 10-bit host address, scanout uses slots 0..959
};
