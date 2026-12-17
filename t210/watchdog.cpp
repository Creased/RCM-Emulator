#include "watchdog.h"

namespace {
constexpr uint32_t Base = 0x100, Stride = 0x20;
constexpr uint32_t Config = 0, Status = 4, Command = 8, Unlock = 12;
constexpr uint32_t Start = 1, Disable = 2, Magic = 0xC45A;
constexpr uint32_t IrqEnable = 1u << 12;
constexpr uint32_t SystemReset = 1u << 14, PmcReset = 1u << 15;
} // namespace

uint32_t Watchdog::Counter::period() const {
  uint32_t count = (config >> 4) & 0xFF;
  return count ? count : 0xFF;
}

uint32_t Watchdog::Counter::status() const {
  if (!enabled)
    return 0;
  uint32_t stage = pulses / period();
  uint32_t irq = stage && (config & IrqEnable) ? 2 : 0;
  return (stage << 12) | ((pulses % period()) << 4) | irq | 1;
}

uint32_t Watchdog::irq_mask() const {
  uint32_t mask = 0;
  for (unsigned i = 0; i < Count; ++i)
    if (counters[i].status() & 2)
      mask |= 1u << i;
  return mask;
}

uint32_t Watchdog::sources() const {
  uint32_t mask = 0;
  for (const auto &counter : counters)
    if (counter.enabled) mask |= 1u << counter.source();
  return mask;
}

void Watchdog::pulses(unsigned source, uint64_t first_us, uint32_t interval_us,
                      uint64_t count, Reset &reset) {
  for (unsigned i = 0; i < Count; ++i) {
    auto &counter = counters[i];
    if (!counter.enabled || counter.source() != source) continue;
    uint32_t remaining = 4 * counter.period() - counter.pulses;
    if (count < remaining) {
      counter.pulses += static_cast<uint32_t>(count);
      continue;
    }

    // Stage 1 raises IRQ if requested. Stages 2 and 3 count without
    // delivering FIQ or a directed core reset. At stage 4, keep the first
    // system reset even if a long sleep crossed several channels' limits.
    counter.enabled = false;
    if (!(counter.config & (SystemReset | PmcReset))) continue;
    uint64_t at = first_us + uint64_t(remaining - 1) * interval_us;
    if (at < reset.at || (at == reset.at && int(i) < reset.index))
      reset = {int(i), at};
  }
}

bool Watchdog::read(uint32_t off, uint32_t &value) const {
  unsigned index = (off - Base) / Stride;
  if (index >= Count)
    return false;
  const auto &counter = counters[index];
  switch (off % Stride) {
  case Config:  value = counter.config; break;
  case Status:  value = counter.status(); break;
  case Command: value = counter.command; break;
  case Unlock:  value = counter.unlock; break;
  default: return false;
  }
  return true;
}

bool Watchdog::write(uint32_t off, uint32_t value) {
  unsigned index = (off - Base) / Stride;
  if (index >= Count)
    return false;
  auto &counter = counters[index];
  switch (off % Stride) {
  case Config:
    if (!counter.enabled)
      counter.config = value & 0x1FFFFF;
    return true;
  case Status:
    return true; // read-only
  case Unlock:
    counter.unlock = value & 0xFFFF;
    return true;
  case Command:
    counter.command = value & (Start | Disable);
    if (value & Start) {
      // Hekate clears a pending IRQ between UNLOCK and DISABLE by
      // re-arming an already enabled counter. Preserve that unlock.
      if (!counter.enabled)
        counter.unlock = 0;
      counter.enabled = true;
      counter.pulses = 0;
    } else {
      if ((value & Disable) && counter.unlock == Magic)
        counter.enabled = false;
      counter.unlock = 0;
    }
    return true;
  default:
    return false;
  }
}
