#pragma once

#include "watchdog.h"
#include <cstdint>

// BPMP side of the legacy interrupt controller. Source latches, controller
// masks and the ARM core's own exception mask are three independent things.
class BpmpEvents {
public:
  uint32_t read_ictlr(uint32_t off) const;
  void write_ictlr(uint32_t off, uint32_t value);
  int irq() const { return selected; }
  uint32_t vector = 0xFFF00018;

  // TMR0..9 and WDT0..4, byte offsets relative to the timer block.
  void timer_write(uint32_t off, uint32_t value, uint64_t now_us);
  uint32_t timer_read(uint32_t off, uint64_t now_us) const;
  uint64_t deadline() const { return next_timer; }
  uint64_t wake_deadline(bool wake_irq = true) const;
  int tick(uint64_t now_us); // returns the watchdog requesting reset, or -1

  // PX6 (VOL+) is pulled high, and goes low when pressed.
  void gpio_sample(bool pressed, bool enabled, uint32_t level, bool clear = false);
  bool gpio_pending() const { return gpio_latch; }
  bool gpio_enabled() const { return sensing; }

private:
  static constexpr unsigned Banks = 6;
  struct Bank {
    uint32_t raw = 0, forced = 0, enabled = 0, fiq = 0;
    uint32_t pending() const { return (raw | forced) & enabled; }
  } banks[Banks];
  int selected = -1;
  void select_irq();
  void source(unsigned id, bool high);
  bool gpio_high = true, gpio_latch = false, sensing = false;

  struct Timer {
    uint32_t ptv = 0;
    uint64_t expiry = UINT64_MAX;
    uint32_t interval() const { return (ptv & 0x1FFFFFFFu) + 1; }
  } timers[10];
  uint64_t next_timer = UINT64_MAX;
  void schedule();
  Watchdog watchdog;
  void update_watchdog_irqs();
};
