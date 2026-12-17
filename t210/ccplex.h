#ifndef T210_CCPLEX_H
#define T210_CCPLEX_H

#include <cstdint>

struct EmuState;

/*
 * CCPLEX - four Cortex-A57 cores in the Tegra X1's main CPU cluster.
 *
 * An RCM payload runs on the BPMP, but it can boot CPU0 itself with bdk's
 * ccplex_boot_cpu0(): rail on, PLLX, CCLK, the CRAIL/C0NC/CE0 partitions,
 * RAM repair, the AArch64 reset vector in SB_AA64_RESET_LOW/HIGH, then
 * RST_CPUG_CMPLX_CLR. hwtest does exactly that for its PCIe probe, because
 * PCIe answers a CPU-complex master only.
 *
 * This model watches those registers and, when the core is released with
 * every precondition met, runs it: a second Unicorn engine in AArch64 mode,
 * entered at EL3 with the MMU off at the programmed vector, sharing IRAM,
 * DRAM, TZRAM and every peripheral model with the BPMP. A release that is
 * missing something does not start the core, and says which precondition
 * was missing - on silicon the core would simply never run.
 *
 * PSCI brings up further cores at EL1h. Each has a separate Unicorn engine,
 * register file, clock, generic timers and interrupt interface. Run them in
 * index order up to the BPMP's current time, charging for instructions and
 * bus accesses. A WFE/WFI on one core leaves the others free to run.
 */

// Power-on state: CPU0 in reset, no vector, clocks off.
void     ccplex_reset(EmuState *state);

// CAR (clock and reset controller) forwarding.
void     ccplex_car_write(EmuState *state, uint32_t offset, uint32_t val);
bool     ccplex_car_read(uint32_t offset, uint32_t *out);

// SB block (SYSREG + 0x200): SB_CSR and the AArch64 reset vector.
uint32_t ccplex_sb_read(uint32_t offset);
void     ccplex_sb_write(EmuState *state, uint32_t offset, uint32_t val);

// A PMC power partition toggled / the CPU rail regulator changed. Losing any
// of them under a running core stops it.
void     ccplex_partition_changed(EmuState *state, int part, bool on);
void     ccplex_rail_changed(EmuState *state);

// Something CPU0 needs in order to run changed (MSELECT reset released, ...):
// a core already out of reset but refused starts if nothing is missing now.
void     ccplex_preconditions_changed(EmuState *state);

// The currently executing A57's clock, in emulated microseconds.
uint64_t ccplex_now_us();

// Charge the active A57 for an MMIO access before dispatching it.
void     ccplex_bus_tick(EmuState *state);

// True while CPU0 is out of reset and executing (not parked on a hung bus).
bool     ccplex_cpu0_running();
// The BPMP must keep advancing time while any A57 is running.
bool     ccplex_any_running();

// TMR10..TMR13 (TMR base + 0x90..0xAF): the timers Tegra210 kernels use as
// per-CPU clock event devices. They count 19.2 MHz cycles and drive GIC SPI
// 176..179. The BPMP and A57s share the same PTV and PCR registers.
uint32_t ccplex_tmr_read(uint32_t off);
void     ccplex_tmr_write(uint32_t off, uint32_t val);

// Advance each running A57 to `until_us`, the BPMP's current time.
void     ccplex_run(EmuState *state, uint64_t until_us);

#endif // T210_CCPLEX_H
