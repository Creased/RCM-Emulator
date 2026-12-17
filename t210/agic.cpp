#include "agic.h"
#include "gic.h"

#include <algorithm>
#include <array>

namespace {
// The APE exposes 56 SPIs (Tegra X1 TRM 23.1.8). TYPER rounds the
// interrupt count to whole 32-ID register banks.
constexpr unsigned First = 32, Count = 56, Spurious = 1023;
constexpr unsigned Type = 0x20 | ((First + Count + 31) / 32 - 1);

struct Interface {
  uint8_t control = 0, pmr = 0;
  uint64_t active = 0;
  unsigned next = Spurious;
};

struct Agic {
  uint8_t control = 0;
  uint64_t enabled = 0, level = 0, software = 0;
  std::array<uint8_t, Count> target{}, priority{};
  Interface cpu[2];

  Agic() { target.fill(1); }
  uint64_t pending() const { return level | software; }
  uint64_t active() const { return cpu[0].active | cpu[1].active; }
} agic;

uint8_t running(const Interface &cpu) {
  uint8_t prio = 0xFF;
  for (unsigned i = 0; i < Count; ++i)
    if (cpu.active & (1ULL << i))
      prio = std::min(prio, agic.priority[i]);
  return prio;
}

// A shared interrupt routed to both outputs can be claimed only once.
// Recompute on state changes so the DSP can sample its line every block.
void update() {
  uint64_t ready = agic.enabled & agic.pending() & ~agic.active();
  for (unsigned n = 0; n < 2; ++n) {
    auto &cpu = agic.cpu[n];
    cpu.next = Spurious;
    if (!agic.control || !cpu.control)
      continue;
    uint8_t limit = std::min(cpu.pmr, running(cpu));
    for (unsigned i = 0; i < Count; ++i) {
      if ((ready & (1ULL << i)) && (agic.target[i] & (1u << n)) &&
          agic.priority[i] < limit) {
        cpu.next = First + i;
        limit = agic.priority[i];
      }
    }
  }
  gic_set_spi(102, agic.cpu[0].next != Spurious);
}

uint8_t dist_byte(bool dsp, uint32_t off) {
  if (off >= 0x420 && off < 0x420 + Count) return agic.priority[off - 0x420];
  // Private interrupt targets identify the reading interface. Linux reads
  // these bytes to find its AGIC target bit before assigning its SPIs.
  if (off >= 0x800 && off < 0x820) return dsp ? 2 : 1;
  if (off >= 0x820 && off < 0x820 + Count) return agic.target[off - 0x820];
  const unsigned byte = (off & 0x7F) - 4;
  if (byte < Count / 8) {
    switch (off & ~0x7Fu) {
    case 0x100: case 0x180: return agic.enabled >> (8 * byte);
    case 0x200: case 0x280: return agic.pending() >> (8 * byte);
    case 0x300: case 0x380: return agic.active() >> (8 * byte);
    }
  }
  switch (off) {
  case 0x000: return agic.control;
  case 0x004: return Type;
  default: return 0;
  }
}

void set_byte(uint32_t off, uint8_t val) {
  if (off >= 0x420 && off < 0x420 + Count) agic.priority[off - 0x420] = val & 0xF8;
  if (off >= 0x820 && off < 0x820 + Count) agic.target[off - 0x820] = val & 3;
  if (off == 0x000) agic.control = val & 3;
  const unsigned byte = (off & 0x7F) - 4;
  if (byte < Count / 8) {
    uint64_t mask = uint64_t(val) << (8 * byte);
    switch (off & ~0x7Fu) {
    case 0x100: agic.enabled |= mask; break;
    case 0x180: agic.enabled &= ~mask; break;
    case 0x200: agic.software |= mask; break;
    case 0x280: agic.software &= ~mask; break;
    case 0x380:
      for (auto &cpu : agic.cpu)
        cpu.active &= ~mask;
      break;
    }
  }
}
} // namespace

void agic_reset() {
  agic = Agic{};
  update();
}

void agic_mailbox(unsigned box, bool full) {
  if (box >= 4) return;
  // No interrupt at reset. A post asserts FULLn, its acknowledgement
  // replaces that level with EMPTYn until the next post.
  agic.level &= ~(0x11ULL << box);
  agic.level |= (full ? 1u : 0x10u) << box;
  update();
}

void agic_set_spi(unsigned spi, bool asserted) {
  if (spi >= Count) return;
  const uint64_t bit = 1ULL << spi;
  if (asserted == bool(agic.level & bit)) return;
  if (asserted) agic.level |= bit;
  else agic.level &= ~bit;
  update();
}

bool agic_irq() { return agic.cpu[1].next != Spurious; }

uint32_t agic_dist_read(bool dsp, uint32_t off, unsigned size) {
  uint32_t val = 0;
  for (unsigned i = 0; i < size && i < 4 && off < 0x1000; ++i, ++off)
    val |= uint32_t(dist_byte(dsp, off)) << (8 * i);
  return val;
}

void agic_dist_write(uint32_t off, unsigned size, uint32_t val) {
  for (unsigned i = 0; i < size && i < 4 && off < 0x1000; ++i, ++off)
    set_byte(off, uint8_t(val >> (8 * i)));
  update();
}

uint32_t agic_cpu_read(bool dsp, uint32_t off) {
  auto &cpu = agic.cpu[dsp];
  switch (off) {
  case 0x00: return cpu.control;
  case 0x04: return cpu.pmr;
  case 0x0C: case 0x20: { // IAR / AIAR
    unsigned id = cpu.next;
    if (id != Spurious) {
      uint64_t bit = 1ULL << (id - First);
      cpu.active |= bit;
      agic.software &= ~bit;
      update();
    }
    return id;
  }
  case 0x14: return running(cpu);
  case 0x18: case 0x28: return cpu.next;
  default: return 0;
  }
}

void agic_cpu_write(bool dsp, uint32_t off, uint32_t val) {
  auto &cpu = agic.cpu[dsp];
  switch (off) {
  case 0x00: cpu.control = val & 3; break;
  case 0x04: cpu.pmr = val & 0xF8; break;
  case 0x10: case 0x24: { // EOIR / AEOIR
    unsigned id = val & 0x3FF;
    if (id >= First && id < First + Count)
      cpu.active &= ~(1ULL << (id - First));
    break;
  }
  }
  update();
}
