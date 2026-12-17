#pragma once

#include "memory_map.h"

// PMC deep power down. The main loop supplies the PMIC power-button level
// while both engines are stopped. Input time and PMC registers live outside
// this latch so a wake neither rewinds the script nor acknowledges the event.
struct Lp0State {
  static constexpr uint32_t PowerWake = 1u << 19; // WAKE2 event 51, PWR_INT_N
  static constexpr uint32_t Warmboot = 1u;        // SCRATCH0
  bool sleeping = false;
  bool masked_edge = false;

  bool enter(uint32_t dpd_enable, bool pressed) {
    if (sleeping || !(dpd_enable & 1))
      return false;
    power_down = pressed;
    sleeping = true;
    masked_edge = false;
    return true;
  }

  bool wake(bool pressed, uint32_t wake2_mask) {
    if (!sleeping)
      return false;
    // Sample masked edges too. Neither unmasking a held key nor entering
    // another sleep with the key still down generates a fresh interrupt.
    bool asserted = pressed && !power_down;
    power_down = pressed;
    masked_edge = asserted && !(wake2_mask & PowerWake);
    if (!asserted || masked_edge)
      return false;
    sleeping = false;
    return true;
  }

  // Without a BootROM, SCRATCH1 names the first ARM instruction of the
  // guest's warmboot stub. Only the two retained, executable RAM windows
  // can supply it. Use 64-bit bounds through the last word of DRAM.
  static const char *resume_error(uint32_t scratch0, uint32_t scratch1) {
    if (!(scratch0 & Warmboot))
      return "SCRATCH0 WARMBOOT bit is clear";
    if (scratch1 & 3)
      return "SCRATCH1 warmboot entry is not word aligned";
    uint64_t pc = scratch1;
    if ((pc >= IRAM_BASE && pc + 4 <= IRAM_BASE + IRAM_SIZE) ||
        (pc >= DRAM_BASE && pc + 4 <= DRAM_BASE + DRAM_WINDOW_SIZE))
      return nullptr;
    return "SCRATCH1 warmboot entry is outside IRAM and DRAM";
  }

  static uint32_t retained_gates(uint32_t old_gates, uint32_t reset_gates = 0) {
    // CRAIL, CE1..3, CELP, CE0, C0NC and C1NC restart in reset state.
    constexpr uint32_t cpu = 1u | (0xFu << 9) | (7u << 14);
    return (old_gates & ~cpu) | (reset_gates & cpu);
  }

private:
  bool power_down = false;
};
