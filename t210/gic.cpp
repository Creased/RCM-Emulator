#include "gic.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

/*
 * GIC-400 model. See gic.h. Register offsets and reset values: ARM IHI 0048B
 * (GICv2 architecture) ch.4, GIC-400 TRM (DDI 0471B) table 3-1 / 3-6.
 */

namespace {
constexpr unsigned CpuMask = (1u << GIC_NR_CPUS) - 1;
constexpr int Spurious = 1023;
constexpr unsigned EoiMode = 1u << 9; // non-secure split EOIR/DIR

struct Interrupt {
  bool enabled = false, group = false, level = false;
  uint8_t priority = 0, target = 1, config = 0; // SPIs default to CPU0
  uint8_t latch = 0; // SGI: one bit per sender. Otherwise edge/software latch.
  int owner = -1;    // shared interrupts can be active on only one CPU
  unsigned sender = 0;

  bool edge() const { return config & 2; }
  bool pending() const { return latch || (!edge() && level); }
};

struct Interface {
  Interrupt local[32];
  uint32_t ctlr = 0, pmr = 0, bpr = 2;
  int stack[GIC_NR_IRQS] = {};
  int depth = 0;
  // Checked by every translated block on this CPU.
  bool dirty = true, irq = false;
  int best = Spurious;
};

uint32_t distributor = 0;
Interrupt shared[GIC_NR_IRQS - 32];
Interface cpus[GIC_NR_CPUS];
unsigned selected = 0;

Interrupt &line(unsigned id) {
  return id < 32 ? cpus[selected].local[id] : shared[id - 32];
}

void invalidate() {
  for (auto &cpu : cpus)
    cpu.dirty = true;
}

int running_prio() {
  auto &cpu = cpus[selected];
  int p = 256;
  for (int i = 0; i < cpu.depth; ++i)
    p = std::min(p, int(line(cpu.stack[i]).priority));
  return p;
}

void drop_priority(Interface &cpu, int id) {
  for (int i = cpu.depth - 1; i >= 0; --i) {
    if (cpu.stack[i] == id) {
      --cpu.depth;
      std::memmove(cpu.stack + i, cpu.stack + i + 1,
                   (cpu.depth - i) * sizeof(cpu.stack[0]));
      break;
    }
  }
}

int best() {
  auto &cpu = cpus[selected];
  if (!cpu.dirty)
    return cpu.best;
  cpu.dirty = false;
  cpu.best = Spurious;
  int priority = 256;
  for (int id = 0; id < GIC_NR_IRQS; ++id) {
    const auto &l = line(id);
    if (l.enabled && l.owner < 0 && l.pending() &&
        (l.target & (1u << selected)) && l.priority < priority) {
      priority = l.priority;
      cpu.best = id;
    }
  }
  // The binary point separates preemption priority from subpriority.
  unsigned shift = cpu.bpr + 1;
  cpu.irq = (distributor & 3) && (cpu.ctlr & 3) && priority < int(cpu.pmr) &&
            (priority >> shift) < (running_prio() >> shift);
  return cpu.best;
}

uint32_t acknowledge() {
  auto &cpu = cpus[selected];
  int id = best();
  if (!cpu.irq || cpu.depth >= GIC_NR_IRQS)
    return Spurious;
  auto &l = line(id);
  l.owner = int(selected);
  l.sender = 0;
  if (id < 16) {
    // Different senders of the same SGI are acknowledged separately.
    while (!(l.latch & (1u << l.sender)))
      ++l.sender;
    l.latch &= ~(1u << l.sender);
  } else {
    l.latch = 0;
  }
  cpu.stack[cpu.depth++] = id;
  invalidate(); // a shared ID must disappear from every other interface
  return unsigned(id) | (l.sender << 10);
}

void end_interrupt(uint32_t token, bool deactivate_only) {
  unsigned id = token & 0x3FF;
  if (id >= GIC_NR_IRQS)
    return;
  auto &l = line(id);
  if (l.owner != int(selected) || (id < 16 && ((token >> 10) & 7) != l.sender))
    return;
  auto &cpu = cpus[selected];
  // Normally EOIR drops the priority before DIR. Also tolerate a direct
  // deactivation without leaving a stale entry on the running stack.
  drop_priority(cpu, id);
  if (deactivate_only || !(cpu.ctlr & EoiMode))
    l.owner = -1;
  invalidate();
}

void set_level(Interrupt &l, bool level) {
  if (level != l.level) {
    if (level && l.edge())
      l.latch = 1;
    l.level = level;
    invalidate();
  }
}

void send_sgi(uint32_t val) {
  unsigned targets;
  switch ((val >> 24) & 3) {
  case 0: targets = (val >> 16) & CpuMask; break;
  case 1: targets = CpuMask & ~(1u << selected); break;
  case 2: targets = 1u << selected; break;
  default: return;
  }
  for (unsigned i = 0; i < GIC_NR_CPUS; ++i) {
    if (targets & (1u << i))
      cpus[i].local[val & 15].latch |= 1u << selected;
  }
}

// Priority, target and SGI source registers support byte and word accesses.
uint8_t read_byte(uint32_t off) {
  if (off >= 0x400 && off < 0x400 + GIC_NR_IRQS)
    return line(off - 0x400).priority;
  if (off >= 0x800 && off < 0x800 + GIC_NR_IRQS)
    return line(off - 0x800).target;
  if (off >= 0xF10 && off < 0xF30)
    return line(off & 15).latch;
  return 0;
}

void write_byte(uint32_t off, uint8_t val) {
  if (off >= 0x400 && off < 0x400 + GIC_NR_IRQS)
    line(off - 0x400).priority = val & 0xF8;
  else if (off >= 0x820 && off < 0x800 + GIC_NR_IRQS)
    line(off - 0x800).target = val & CpuMask;
  else if (off >= 0xF10 && off < 0xF20)
    line(off & 15).latch &= ~val;
  else if (off >= 0xF20 && off < 0xF30)
    line(off & 15).latch |= val & CpuMask;
}
} // namespace

void gic_select_cpu(unsigned cpu) {
  if (cpu < GIC_NR_CPUS)
    selected = cpu;
}

void gic_reset_cpu(unsigned cpu) {
  if (cpu >= GIC_NR_CPUS)
    return;
  cpus[cpu] = Interface{};
  for (int id = 0; id < 32; ++id) {
    auto &l = cpus[cpu].local[id];
    l.target = 1u << cpu;
    if (id < 16) {
      l.enabled = true;
      l.config = 2; // SGIs are always enabled and edge triggered
    }
  }
  for (auto &l : shared)
    if (l.owner == int(cpu))
      l.owner = -1;
  invalidate();
}

void gic_reset() {
  selected = 0;
  distributor = 0;
  for (auto &l : shared)
    l = Interrupt{};
  for (unsigned i = 0; i < GIC_NR_CPUS; ++i)
    gic_reset_cpu(i);
}

uint32_t gic_dist_read(uint32_t off, unsigned size) {
  switch (off) {
  case 0x000: return distributor;
  case 0x004: return (1u << 10) | ((GIC_NR_CPUS - 1) << 5) | (GIC_NR_IRQS / 32 - 1);
  case 0x008: return 0x0200143B;    // GIC-400, implementer ARM
  case 0xFE8: return 0x2B;          // PIDR2: GICv2
  case 0xFD0: return 0x04;
  case 0xFE0: return 0x90;
  case 0xFE4: return 0xB4;
  case 0xFEC: return 0x00;
  case 0xFF0: return 0x0D;
  case 0xFF4: return 0xF0;
  case 0xFF8: return 0x05;
  case 0xFFC: return 0xB1;
  }
  size = std::min(size, 4u);
  uint32_t result = 0;
  if (off >= 0x080 && off < 0x400) {
    unsigned base = (off & 0x7F) * 8;
    for (unsigned i = 0; i < size * 8 && base + i < GIC_NR_IRQS; ++i) {
      const auto &l = line(base + i);
      bool bit;
      switch (off & ~0x7Fu) {
      case 0x080: bit = l.group; break;
      case 0x100: case 0x180: bit = l.enabled; break;
      case 0x200: case 0x280: bit = l.pending(); break;
      default: bit = l.owner >= 0; break; // ISACTIVER / ICACTIVER
      }
      if (bit)
        result |= 1u << i;
    }
  } else if (off >= 0xC00 && off < 0xC00 + GIC_NR_IRQS / 4) {
    unsigned base = (off - 0xC00) * 4;
    for (unsigned i = 0; i < size * 4 && base + i < GIC_NR_IRQS; ++i)
      result |= uint32_t(line(base + i).config) << (2 * i);
  } else {
    for (unsigned i = 0; i < size; ++i)
      result |= uint32_t(read_byte(off + i)) << (8 * i);
  }
  return result;
}

void gic_dist_write(uint32_t off, unsigned size, uint32_t val) {
  invalidate();
  size = std::min(size, 4u);
  if (off == 0) {
    distributor = val & 3;
  } else if (off == 0xF00) {
    send_sgi(val);
  } else if (off >= 0x080 && off < 0x400) {
    unsigned base = (off & 0x7F) * 8;
    for (unsigned i = 0; i < size * 8 && base + i < GIC_NR_IRQS; ++i) {
      unsigned id = base + i;
      auto &l = line(id);
      bool bit = val & (1u << i);
      if ((off & ~0x7Fu) == 0x080) {
        l.group = bit;
        continue;
      }
      if (!bit)
        continue;
      switch (off & ~0x7Fu) {
      case 0x100: l.enabled = true; break;
      case 0x180: if (id >= 16) l.enabled = false; break;
      case 0x200: if (id >= 16) l.latch = 1; break;
      case 0x280: if (id >= 16) l.latch = 0; break;
      case 0x300:
        if (l.owner < 0)
          l.owner = int(selected);
        break;
      case 0x380:
        if (l.owner >= 0) {
          drop_priority(cpus[l.owner], id);
          l.owner = -1;
        }
        break;
      }
    }
  } else if (off >= 0xC00 && off < 0xC00 + GIC_NR_IRQS / 4) {
    unsigned base = (off - 0xC00) * 4;
    for (unsigned i = 0; i < size * 4 && base + i < GIC_NR_IRQS; ++i)
      if (base + i >= 16)
        line(base + i).config = (val >> (2 * i)) & 3;
  } else {
    for (unsigned i = 0; i < size; ++i)
      write_byte(off + i, uint8_t(val >> (8 * i)));
  }
}

uint32_t gic_cpu_read(uint32_t off, unsigned size) {
  (void)size;
  const auto &cpu = cpus[selected];
  switch (off) {
  case 0x00: return cpu.ctlr;
  case 0x04: return cpu.pmr;
  case 0x08: case 0x1C: return cpu.bpr;
  case 0x0C: case 0x20: return acknowledge();
  case 0x14: return std::min(255, running_prio());
  case 0x18: case 0x28: return best();
  case 0xFC: return 0x0202143B;     // GICC_IIDR, GIC-400
  default: return 0;
  }
}

void gic_cpu_write(uint32_t off, unsigned size, uint32_t val) {
  (void)size;
  auto &cpu = cpus[selected];
  cpu.dirty = true;
  switch (off) {
  case 0x00: cpu.ctlr = val & 0x3FF; break;
  case 0x04: cpu.pmr = val & 0xF8; break;
  case 0x08: case 0x1C: cpu.bpr = val & 7; break;
  case 0x10: case 0x24: end_interrupt(val, false); break;
  case 0x1000: end_interrupt(val, true); break;
  }
}

void gic_set_spi(int spi, bool level) {
  if (spi >= 0 && spi < GIC_NR_IRQS - 32)
    set_level(shared[spi], level);
}

void gic_set_ppi(int id, bool level) {
  if (id >= 16 && id < 32)
    set_level(line(id), level);
}

bool gic_irq_pending() {
  best();
  return cpus[selected].irq;
}

int gic_highest_pending() { return best(); }

void gic_describe(int id, char *buf, unsigned n) {
  if (id < 0 || id >= GIC_NR_IRQS) {
    std::snprintf(buf, n, "?");
    return;
  }
  const auto &cpu = cpus[selected];
  const auto &l = line(id);
  std::snprintf(buf, n, "dctlr %u cctlr %u pmr %02X id%d en %d line %d latch %d act %d prio %02X depth %d",
                distributor, cpu.ctlr, cpu.pmr, id, l.enabled, l.level, l.latch,
                l.owner >= 0, l.priority, cpu.depth);
}
