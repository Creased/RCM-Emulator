#include "bpmp_events.h"

#include <algorithm>

namespace {
constexpr unsigned GPIO6 = 87, WDT_CPU = 123, WDT_AVP = 124;
constexpr unsigned timer_irq[] = {156, 0, 1, 41, 42, 121, 152, 153, 154, 155};
constexpr uint32_t Enable = 1u << 31, Periodic = 1u << 30, Clear = 1u << 30;

// TMR0 follows TMR9. The gap after TMR2 holds TIMERUS and its config.
int timer_index(uint32_t off) {
  if (off & 3) return -1;
  if (off < 0x10) return 1 + off / 8;
  if (off >= 0x50 && off < 0x88) return 3 + (off - 0x50) / 8;
  return off == 0x88 || off == 0x8C ? 0 : -1;
}
} // namespace

void BpmpEvents::select_irq() {
  selected = -1;
  for (unsigned i = 0; i < Banks; ++i) {
    uint32_t bits = banks[i].pending() & ~banks[i].fiq;
    if (bits) {
      selected = 32 * i + __builtin_ctz(bits);
      break;
    }
  }
}

void BpmpEvents::source(unsigned id, bool high) {
  auto &raw = banks[id / 32].raw;
  uint32_t bit = 1u << (id % 32);
  if (bool(raw & bit) == high) return;
  raw ^= bit;
  select_irq();
}

uint32_t BpmpEvents::read_ictlr(uint32_t off) const {
  if (off / 0x100 >= Banks) return 0;
  const auto &b = banks[off / 0x100];
  switch (off & 0xFF) {
  case 0x04: return b.pending() & ~b.fiq; // VIRQ_COP
  case 0x0C: return b.pending() & b.fiq;  // VFIQ_COP, no FIQ delivery
  case 0x10: return b.raw;
  case 0x14: return b.forced;
  case 0x30: return b.enabled;
  case 0x3C: return b.fiq;
  default: return 0;
  }
}

void BpmpEvents::write_ictlr(uint32_t off, uint32_t value) {
  if (off / 0x100 >= Banks) return;
  auto &b = banks[off / 0x100];
  switch (off & 0xFF) {
  case 0x18: b.forced |= value; break;
  case 0x1C: b.forced &= ~value; break;
  case 0x30: b.enabled = value; break;
  case 0x34: b.enabled |= value; break;
  case 0x38: b.enabled &= ~value; break;
  case 0x3C: b.fiq = value; break;
  default: return;
  }
  select_irq();
}

void BpmpEvents::gpio_sample(bool pressed, bool enabled, uint32_t level, bool clear) {
  constexpr uint32_t pin = 1u << 6;
  bool high = !pressed, active = high == bool(level & pin);
  bool edge = level & (pin << 8), either = level & (pin << 16);
  sensing = enabled;
  if (clear || !enabled) gpio_latch = false;
  // Clearing an asserted level immediately raises it again. A held edge
  // never relatches until the input really changes.
  if (enabled && (edge ? high != gpio_high && (either || active) : active))
    gpio_latch = true;
  gpio_high = high;
  source(GPIO6, gpio_latch);
}

void BpmpEvents::schedule() {
  next_timer = UINT64_MAX;
  for (const auto &t : timers)
    next_timer = std::min(next_timer, t.expiry);
}

uint64_t BpmpEvents::wake_deadline(bool wake_irq) const {
  // A masked periodic timer may be very fast. Skip directly to the next
  // eligible wakeup and still latch all elapsed timers there.
  uint64_t next = UINT64_MAX;
  uint32_t sources = watchdog.sources();
  for (unsigned i = 0; i < 10; ++i) {
    unsigned id = timer_irq[i];
    const auto &b = banks[id / 32];
    if ((sources & (1u << i)) ||
        (wake_irq && (b.enabled & ~b.fiq & (1u << (id % 32)))))
      next = std::min(next, timers[i].expiry);
  }
  return next;
}

void BpmpEvents::timer_write(uint32_t off, uint32_t value, uint64_t now) {
  int i = timer_index(off);
  if (i < 0) {
    if (watchdog.write(off, value)) update_watchdog_irqs();
    return;
  }
  if (off & 4) {
    if (value & Clear) source(timer_irq[i], false);
    return;
  }
  auto &t = timers[i];
  t.ptv = value;
  t.expiry = value & Enable ? now + t.interval() : UINT64_MAX;
  schedule();
}

uint32_t BpmpEvents::timer_read(uint32_t off, uint64_t now) const {
  int i = timer_index(off);
  if (i < 0) {
    uint32_t value = 0;
    return watchdog.read(off, value) ? value : 0;
  }
  const auto &t = timers[i];
  if (!(off & 4)) return t.ptv;
  if (!(t.ptv & Enable) || now >= t.expiry) return 0;
  return uint32_t(t.expiry - now - 1) & 0x1FFFFFFF;
}

int BpmpEvents::tick(uint64_t now) {
  if (now < next_timer) return -1;
  Watchdog::Reset reset;
  for (unsigned i = 0; i < 10; ++i) {
    auto &t = timers[i];
    if (t.expiry > now || !(t.ptv & Enable)) continue;
    source(timer_irq[i], true);
    // Keep timer phase across long FLOW sleeps. Multiple pulses coalesce
    // into one pending IRQ but the watchdog must count every one of them.
    uint64_t first = t.expiry;
    uint64_t count = 1;
    if (t.ptv & Periodic) {
      count += (now - first) / t.interval();
      t.expiry += count * t.interval();
    } else {
      t.ptv &= ~Enable;
      t.expiry = UINT64_MAX;
    }
    watchdog.pulses(i, first, t.interval(), count, reset);
  }
  schedule();
  update_watchdog_irqs();
  return reset.index;
}

void BpmpEvents::update_watchdog_irqs() {
  uint32_t mask = watchdog.irq_mask();
  source(WDT_CPU, mask & 0x0F);
  source(WDT_AVP, mask & 0x10);
}
