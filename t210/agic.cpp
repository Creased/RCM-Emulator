#include "agic.h"
#include "gic.h"

#include <algorithm>

namespace {
constexpr unsigned First = 32, Count = 8, Spurious = 1023;

struct Interface {
  uint8_t control = 0, pmr = 0, active = 0;
  unsigned next = Spurious;
};

struct Agic {
  uint8_t control = 0, enabled = 0, level = 0, software = 0;
  uint8_t target[Count] = {1, 1, 1, 1, 1, 1, 1, 1};
  uint8_t priority[Count] = {};
  Interface cpu[2];

  uint8_t pending() const { return level | software; }
  uint8_t active() const { return cpu[0].active | cpu[1].active; }
} agic;

uint8_t running(const Interface &cpu) {
  uint8_t prio = 0xFF;
  for (unsigned i = 0; i < Count; ++i)
    if (cpu.active & (1u << i))
      prio = std::min(prio, agic.priority[i]);
  return prio;
}

// A shared interrupt routed to both outputs can be claimed only once.
// Recompute on state changes so the DSP can sample its line every block.
void update() {
  unsigned ready = agic.enabled & agic.pending() & ~agic.active();
  for (unsigned n = 0; n < 2; ++n) {
    auto &cpu = agic.cpu[n];
    cpu.next = Spurious;
    if (!agic.control || !cpu.control)
      continue;
    uint8_t limit = std::min(cpu.pmr, running(cpu));
    for (unsigned i = 0; i < Count; ++i) {
      if ((ready & (1u << i)) && (agic.target[i] & (1u << n)) &&
          agic.priority[i] < limit) {
        cpu.next = First + i;
        limit = agic.priority[i];
      }
    }
  }
  gic_set_spi(102, agic.cpu[0].next != Spurious);
}

uint8_t dist_byte(uint32_t off) {
  if (off >= 0x420 && off < 0x420 + Count) return agic.priority[off - 0x420];
  if (off >= 0x820 && off < 0x820 + Count) return agic.target[off - 0x820];
  switch (off) {
  case 0x000: return agic.control;
  case 0x004: return 0x21; // Two interfaces, IDs through 63
  case 0x104: case 0x184: return agic.enabled;
  case 0x204: case 0x284: return agic.pending();
  case 0x304: case 0x384: return agic.active();
  default: return 0;
  }
}

void set_byte(uint32_t off, uint8_t val) {
  if (off >= 0x420 && off < 0x420 + Count) agic.priority[off - 0x420] = val & 0xF8;
  if (off >= 0x820 && off < 0x820 + Count) agic.target[off - 0x820] = val & 3;
  switch (off) {
  case 0x000: agic.control = val & 3; break;
  case 0x104: agic.enabled |= val; break;
  case 0x184: agic.enabled &= ~val; break;
  case 0x204: agic.software |= val; break;
  case 0x284: agic.software &= ~val; break;
  case 0x384:
    for (auto &cpu : agic.cpu)
      cpu.active &= ~val;
    break;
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
  agic.level &= ~(0x11u << box);
  agic.level |= (full ? 1u : 0x10u) << box;
  update();
}

bool agic_irq() { return agic.cpu[1].next != Spurious; }

uint32_t agic_dist_read(uint32_t off, unsigned size) {
  uint32_t val = 0;
  for (unsigned i = 0; i < size && i < 4 && off < 0x1000; ++i, ++off)
    val |= uint32_t(dist_byte(off)) << (8 * i);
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
      unsigned bit = 1u << (id - First);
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
      cpu.active &= ~(1u << (id - First));
    break;
  }
  }
  update();
}
