#include "dc_color.h"

#include <algorithm>

namespace {
// Tegra X1 TRM 24.7.9-20, 24.8.38 and 24.8.68. The indirect read ports
// follow DC_COM_CMU_LUT{1,2}_READ in bdk/display/di.h.
constexpr uint32_t Csc = 0x32A, LutMask = 0x333;
constexpr uint32_t Lut1 = 0x336, Lut2 = 0x337;
constexpr uint32_t Read1 = 0x338, Read2 = 0x339;
constexpr uint32_t ColorControl = 0x430, BlendBackground = 0x4E4;
constexpr uint32_t CmuEnable = 1u << 20;
constexpr uint32_t AddrMask[] = {0xFF, 0x3FF};

// TRM 24.3.14. Drop the eight fractional bits after summing the products.
// LUT2 has one entry per level in the dark region, then one per eight levels.
unsigned lut2_index(int sum) {
  int level = std::clamp(sum / 256, 0, 4095);
  return level < 512 ? level : 512 + (level - 512) / 8;
}
} // namespace

bool DcColor::write(uint32_t index, uint32_t value) {
  bool changed = false;
  if (index >= Csc && index < Csc + 9) {
    uint32_t i = index - Csc;
    int16_t &k = matrix[i / 3][i % 3];
    int coefficient = int(value & 0x1FF) - int(value & 0x200);
    changed = k != coefficient;
    k = coefficient;
  } else if (index == LutMask) {
    mask = value & 0x303;
  } else if (index == Lut1 || index == Lut2) {
    unsigned table = index - Lut1;
    unsigned addr = value & AddrMask[table];
    write_addr[table] = addr;
    unsigned channel = (mask >> (table * 8)) & 3; // 0 all, 1 R, 2 G, 3 B
    for (unsigned c = 0; c < 3; ++c) {
      if (channel && channel != c + 1)
        continue;
      if (index == Lut1) {
        uint16_t data = (value >> 16) & 0xFFF;
        changed |= lut1[c][addr] != data;
        lut1[c][addr] = data;
      } else {
        uint8_t data = (value >> 16) & 0xFF;
        changed |= lut2[c][addr] != data;
        lut2[c][addr] = data;
      }
    }
  } else if (index == Read1 || index == Read2) {
    unsigned table = index - Read1;
    read_cmd[table] = value & ((AddrMask[table] << 8) | 1);
  } else if (index == ColorControl) {
    // Apply enable immediately, as with the other simplified DC updates.
    changed = (control ^ value) & CmuEnable;
    control = value;
  } else if (index == BlendBackground) {
    changed = bg != value;
    bg = value;
  } else {
    return false;
  }
  if (changed)
    ++generation;
  return true;
}

bool DcColor::read(uint32_t index, uint32_t &value) const {
  if (index >= Csc && index < Csc + 9) {
    uint32_t i = index - Csc;
    value = matrix[i / 3][i % 3] & 0x3FF;
  } else if (index == LutMask) {
    value = mask;
  } else if (index == Lut1 || index == Lut2) {
    unsigned table = index - Lut1;
    value = write_addr[table];
    if (read_cmd[table] & 1) {
      // Debug reads complete immediately. Expose the selected channel,
      // defaulting to red for a broadcast mask.
      unsigned channel = (mask >> (table * 8)) & 3;
      unsigned c = channel ? channel - 1 : 0;
      unsigned addr = read_cmd[table] >> 8;
      uint32_t data = table ? lut2[c][addr] : lut1[c][addr];
      value |= data << 16;
    }
  } else if (index == Read1 || index == Read2) {
    value = read_cmd[index - Read1];
  } else if (index == ColorControl) {
    value = control;
  } else if (index == BlendBackground) {
    value = bg;
  } else {
    return false;
  }
  return true;
}

uint32_t DcColor::background() const {
  // BLEND_BACKGROUND_COLOR has red in the low byte. Scanout is opaque.
  return 0xFF000000u | ((bg & 0xFF) << 16) | (bg & 0xFF00) | ((bg >> 16) & 0xFF);
}

void DcColor::apply(uint32_t *pixels, std::size_t count) const {
  if (!(control & CmuEnable))
    return;

  if (!(matrix[0][1] || matrix[0][2] || matrix[1][0] ||
        matrix[1][2] || matrix[2][0] || matrix[2][1])) {
    // A diagonal matrix makes the channels independent. Fold both tables
    // and the gain into one lookup per component, e.g. for palette fades.
    uint32_t map[3][256];
    for (unsigned c = 0; c < 3; ++c) {
      for (unsigned v = 0; v < 256; ++v) {
        unsigned slot = lut2_index(lut1[c][v] * matrix[c][c]);
        map[c][v] = uint32_t(lut2[c][slot]) << (16 - 8 * c);
      }
    }
    for (std::size_t i = 0; i < count; ++i) {
      uint32_t p = pixels[i];
      pixels[i] = 0xFF000000u | map[0][(p >> 16) & 255] |
                  map[1][(p >> 8) & 255] | map[2][p & 255];
    }
    return;
  }

  for (std::size_t i = 0; i < count; ++i) {
    uint32_t p = pixels[i];
    int r = lut1[0][(p >> 16) & 255];
    int g = lut1[1][(p >> 8) & 255];
    int b = lut1[2][p & 255];
    uint32_t rgb = 0xFF;
    for (unsigned c = 0; c < 3; ++c) {
      const auto &k = matrix[c];
      int sum = k[0] * r + k[1] * g + k[2] * b;
      rgb = (rgb << 8) | lut2[c][lut2_index(sum)];
    }
    pixels[i] = rgb;
  }
}
