#include "bcm4356.h"

#include <algorithm>

namespace {
constexpr uint32_t Page = 0x1000;
constexpr uint32_t Cores = 0x18000000, Wrappers = 0x18100000, Erom = 0x18109000;
constexpr unsigned ChipCommon = 0, Cr4 = 2, Pcie = 3;
constexpr uint32_t Clock = 1, ForceClock = 2, CpuHalt = 0x20;
constexpr uint32_t IoSet = 0x400, IoClear = 0x404, IoControl = 0x408, ResetControl = 0x800;

// Each AI enumeration record describes one Broadcom core with a 4 KiB
// register page and its wrapper. The order fixes both addresses.
struct Component { uint32_t id, revision; };
constexpr std::array<Component, 4> components = {{
    {0x800, 47}, // ChipCommon
    {0x812, 43}, // D11
    {0x83E, 2},  // ARM Cortex-R4
    {0x83C, 11}, // PCIe Gen2
}};

uint32_t descriptor(unsigned word) {
  unsigned index = word / 4;
  if (index >= components.size())
    return word == 4 * components.size() ? 0xF : 0;
  switch (word % 4) {
  case 0: return (0x4BFu << 20) | (components[index].id << 8) | 1;
  case 1: return (components[index].revision << 24) | (1u << 19) | (1u << 9) | 1;
  case 2: return (Cores + index * Page) | 0x05;
  default: return (Wrappers + index * Page) | 0x85;
  }
}

bool valid(uint32_t off, unsigned size, uint32_t limit) {
  return (size == 1 || size == 2 || size == 4) && off <= limit - size;
}

uint32_t target(uint32_t off, uint32_t win, uint32_t win2) {
  uint32_t pages[] = {win, win2, Cores + Pcie * Page, Cores + ChipCommon * Page};
  return (pages[off / Page] & ~(Page - 1)) | (off & (Page - 1));
}

uint32_t merged(uint32_t prior, uint32_t value, uint32_t mask) {
  return (prior & ~mask) | (value & mask);
}
} // namespace

Bcm4356::Bcm4356() : ram(Bar2Size) {
  reset();
}

void Bcm4356::reset() {
  std::fill(ram.begin(), ram.end(), 0);
  scratch.fill(0);
  cores.fill(Core{});
  cores[Cr4].clock = 0;
  cores[Cr4].reset = 1;
  halted = running = false;
}

uint32_t Bcm4356::bar2_read(uint32_t off, unsigned size) const {
  if (!valid(off, size, Bar2Size)) return UINT32_MAX;
  uint32_t value = 0;
  for (unsigned i = 0; i < size; ++i)
    value |= uint32_t(ram[off + i]) << (8 * i);
  return value;
}

void Bcm4356::bar2_write(uint32_t off, uint32_t value, unsigned size) {
  if (!valid(off, size, Bar2Size)) return;
  for (unsigned i = 0; i < size; ++i)
    ram[off + i] = uint8_t(value >> (8 * i));
}

uint32_t Bcm4356::bar0_read(uint32_t off, uint32_t win, uint32_t win2, unsigned size) const {
  if (!valid(off, size, Bar0Size)) return UINT32_MAX;
  // Split unaligned accesses at register boundaries. Each register is
  // sampled once, including when a read straddles the two window pages.
  uint32_t result = 0;
  for (unsigned i = 0; i < size;) {
    uint32_t pos = off + i, aligned = pos & ~3u;
    unsigned lane = pos & 3, n = std::min(size - i, 4 - lane);
    uint32_t value = aligned < 0x4000 ? read_word(target(aligned, win, win2))
                                     : scratch[(aligned - 0x4000) / 4];
    uint32_t mask = UINT32_MAX >> (8 * (4 - n));
    result |= ((value >> (8 * lane)) & mask) << (8 * i);
    i += n;
  }
  return result;
}

void Bcm4356::bar0_write(uint32_t off, uint32_t value, uint32_t win, uint32_t win2, unsigned size) {
  if (!valid(off, size, Bar0Size)) return;
  for (unsigned i = 0; i < size;) {
    uint32_t pos = off + i, aligned = pos & ~3u;
    unsigned lane = pos & 3, n = std::min(size - i, 4 - lane);
    uint32_t mask = (UINT32_MAX >> (8 * (4 - n))) << (8 * lane);
    uint32_t data = ((value >> (8 * i)) << (8 * lane)) & mask;
    if (aligned < 0x4000) {
      write_word(target(aligned, win, win2), data, mask);
    } else {
      auto &word = scratch[(aligned - 0x4000) / 4];
      word = merged(word, data, mask);
    }
    i += n;
  }
}

uint32_t Bcm4356::read_word(uint32_t address) const {
  if (address < Bar2Size) return bar2_read(address);
  uint32_t off = address & (Page - 1);
  if (address - Erom < Page) return descriptor(off / 4);
  unsigned wrapper = (address - Wrappers) / Page;
  if (wrapper < cores.size()) {
    if (off == IoControl) return cores[wrapper].clock;
    if (off == ResetControl) return cores[wrapper].reset;
    return 0;
  }
  unsigned index = (address - Cores) / Page;
  if (index >= cores.size()) return 0;
  uint32_t value = cores[index].regs[off / 4];
  if (index == ChipCommon) {
    switch (off) {
    // The AI type selects the enumeration ROM. The low fields retain the
    // BCM4356 identity and revision 2 used by the original PCIe probe.
    case 0x000: return (1u << 28) | (uint32_t(components.size()) << 24) | 0x00024356;
    case 0x004: return 1u << 28;   // PMU present
    case 0x0FC: return Erom;
    case 0x1E0: return value | 0x30000; // ALP and HT clocks available
    case 0x604: return 24; // PMU revision
    }
  } else if (index == Cr4) {
    // Two instruction and four data banks, 128 KiB per bank.
    if (off == 0x04) return 0x42;
    if (off == 0x44) return cores[Cr4].regs[0x40 / 4] < 6 ? 15 : 0;
  } else if (index == Pcie && hooks.read) {
    uint32_t result;
    if (hooks.read(off, result)) return result;
  }
  return value;
}

void Bcm4356::write_word(uint32_t address, uint32_t value, uint32_t mask) {
  if (address < Bar2Size) {
    bar2_write(address, merged(bar2_read(address), value, mask));
    return;
  }
  unsigned off = address & (Page - 1);
  unsigned wrapper = (address - Wrappers) / Page;
  if (wrapper < cores.size()) {
    auto &core = cores[wrapper];
    switch (off) {
    case IoSet: core.clock |= value; break;
    case IoClear: core.clock &= ~value; break;
    case IoControl: core.clock = merged(core.clock, value, mask); break;
    case ResetControl: core.reset = merged(core.reset, value, mask) & 1; break;
    default: return;
    }
    if (wrapper == Cr4) update_cr4();
    return;
  }
  unsigned index = (address - Cores) / Page;
  if (index >= cores.size()) return;
  if (index == ChipCommon && off == 0x80 && value) {
    // The host can reset the chip through the ChipCommon watchdog.
    if (hooks.run) hooks.run(false);
    reset();
    return;
  }
  if (index == Pcie && hooks.write && hooks.write(off, value, mask)) return;
  auto &word = cores[index].regs[off / 4];
  word = merged(word, value, mask);
}

void Bcm4356::update_cr4() {
  const auto &cpu = cores[Cr4];
  if (cpu.clock & CpuHalt) halted = true;
  if (running && (cpu.reset || halted)) {
    running = false;
    if (hooks.run) hooks.run(false);
  }
  // A firmware download holds CPUHALT through reset. Start exactly once
  // when the core has been released with a normal, unforced clock.
  if (halted && !cpu.reset && (cpu.clock & (Clock | ForceClock | CpuHalt)) == Clock) {
    halted = false;
    running = true;
    if (hooks.run) hooks.run(true);
  }
}
