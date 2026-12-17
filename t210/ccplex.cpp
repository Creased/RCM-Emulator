#include "ccplex.h"
#include "adsp.h"
#include "bpmp.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <memory>

#include <unicorn/unicorn.h>

#if UC_API_MAJOR > 2 || (UC_API_MAJOR == 2 && UC_API_MINOR >= 1)
#define CCPLEX_CPU_MMU
#endif

#include "../emu_state.h"
#include "memory_map.h"
#include "mmio.h"
#include "pcie.h"
#include "gic.h"
#include "write_hook.h"

// ==========================================================================
// Registers (bdk soc/clock.h, soc/t210.h, soc/pmc.h; Tegra X1 TRM ch.5/16)
// ==========================================================================

#define CAR_CCLK_BURST_POLICY  0x020
#define  CCLK_RUN_SRC(v)       (((v) >> 4) & 0xF)
#define  CCLK_SRC_PLLX_OUT0_LJ 8
#define  CCLK_SRC_PLLX_OUT0    14
#define CAR_PLLX_BASE          0x0E0
#define  PLL_BASE_ENABLE       (1u << 30)
#define CAR_CLK_OUT_ENB_V      0x360
#define CAR_CLK_ENB_V_SET      0x440
#define CAR_CLK_ENB_V_CLR      0x444
#define  CLK_V_CPUG            0
#define  CLK_V_MSELECT         3
#define CAR_RST_CPUG_CMPLX_SET 0x450
#define CAR_RST_CPUG_CMPLX_CLR 0x454
// RST_CPU_CMPLX_SET (TRM 5.2.113) has RST_CPUG_CMPLX's fields and reset value:
// it is the active cluster's view, and the Switch runs the G cluster. Its
// CLR partner at 0x344 is not in the TRM; it pairs the way every SET does.
#define CAR_RST_CPU_CMPLX_SET  0x340
#define CAR_RST_CPU_CMPLX_CLR  0x344
// CLK_CPUG_CMPLX (TRM 5.2.122, reset 0) and its SET/CLR strobes (5.2.154/155):
// CPUGn_CLK_STP (bits 11:8) stops core n's clock. Like the peripheral banks,
// all three read back the register.
#define CAR_CLK_CPUG_CMPLX     0x378
#define CAR_CLK_CPUG_CMPLX_SET 0x460
#define CAR_CLK_CPUG_CMPLX_CLR 0x464
#define  CPU_CLK_STP(id)       (1u << (8 + (id)))
// RST_CPUG_CMPLX (TRM 5.2.152, reset 0x2000feef). CPU0 runs once nCPUPORESET
// (CPURESET0, bit 0), nCORERESET (CORERESET0, bit 16), nL2RESET (bit 24) and
// the nonCPU region's reset (NONCPURESET, bit 29) are all released.
// ccplex_boot_cpu0() also clears PRESETDBG (bit 30), but that only resets
// the CoreSight debug logic, which a core runs without; the DBGRESET/
// WDRESET/DERESET bits in 15:4 are reserved on this SoC.
#define  RST_CPUG_CMPLX_RESET  0x2000FEEFu
#define  RST_CPU_MASK(id)      (0x10001u << (id))
#define  RST_SHARED            ((1u << 24) | (1u << 29))

// SB block, SYSREG + 0x200.
#define SB_CSR                 0x00
#define SB_AA64_RESET_LOW      0x30
#define SB_AA64_RESET_HIGH     0x34
#define  SB_AA64_RST_AARCH64_MODE_EN (1u << 0)

// PMC partitions carrying the cluster and its individual cores.
#define POWER_RAIL_CRAIL       0
#define POWER_RAIL_CE1         9
#define POWER_RAIL_CE0         14
#define POWER_RAIL_C0NC        15

// ==========================================================================
// Timing
// ==========================================================================
//
// PLLX runs the A57s at ~1 GHz. Retiring one instruction per nanosecond is
// the right order of magnitude, and it is ten times the rate the BPMP clock
// model uses.
//
// A bus access is not free. From the A57, a register read goes out through
// MSELECT and the APC bridge onto a 100-odd MHz APB, and costs a few hundred
// nanoseconds. Charging it keeps a udelay() loop - which is nothing but
// TIMERUS reads - at a realistic few million accesses per emulated second
// instead of a billion instructions of busy-wait.
static constexpr uint64_t NS_PER_INSN = 1;
static constexpr uint64_t NS_PER_BUS_ACCESS = 250;

// ==========================================================================
// Reset entry
// ==========================================================================
//
// A real A57 comes out of reset at EL3 in AArch64 and fetches from the
// SB_AA64_RESET vector. Unicorn creates its ARM64 core at EL1 instead (a
// backward-compatibility choice in its cpu init), and it cannot be moved:
// writing PSTATE updates the mode bits but not the translator's cached
// hflags, so the first `msr scr_el3` still decodes as EL1 and is UNDEFINED.
// Nor can an exception carry it up, because Unicorn never delivers guest
// exceptions - SMC and friends end the run.
//
// ERET can. Its helper takes the current EL from PSTATE - which the register
// write did update - reads SPSR_EL3/ELR, and rebuilds hflags for the target
// EL. A one-instruction trampoline runs in a private page with PSTATE =
// EL3h/DAIF masked. SPSR_EL3 selects EL3h at reset or EL1h for PSCI.
// The translator fetches the new PC's address from ELR at the EL it thinks
// it is at (EL1), so ELR_EL1 carries it too. One ERET later the core is at
// EL3h with interrupts masked and the MMU off: architectural reset state.
//
// The page sits at 1 TiB: inside the A57's 44-bit physical space, far
// outside the Tegra's, so it can never alias anything a payload can reach.
static constexpr uint64_t RESET_TRAMPOLINE = 0x10000000000ULL;
static constexpr uint32_t A64_ERET = 0xD69F03E0;
static constexpr uint64_t CLEAR_EXCLUSIVE = RESET_TRAMPOLINE + 4;
static constexpr uint32_t A64_CLREX = 0xD5033F5F;
static constexpr uint32_t A64_WFE = 0xD503205F;
static constexpr uint32_t A64_WFI = 0xD503207F;
static constexpr uint64_t PSTATE_EL3H_DAIF = 0x3CD;
static constexpr uint64_t PSTATE_EL1H_DAIF = 0x3C5;

namespace {

enum class Power { Off, Running, Hung };

struct Cluster {
  uint32_t rst_cpug = RST_CPUG_CMPLX_RESET;
  uint32_t clk_cpug = 0;
  uint32_t clk_enb_v = 0;
  uint32_t cclk_burst = 0;
  uint32_t pllx_base = 0;
  uint32_t sb_csr = 0;
  uint32_t sb_rst_lo = 0;
  uint32_t sb_rst_hi = 0;
  const char *last_refusal = nullptr;
  unsigned last_cpu = 0;
  uint64_t counter = 0;
};

struct CodePage {
  uint64_t base;
  uint64_t version;
  uint8_t bytes[4096];
};
struct XlatEntry { uint64_t va_page; uint64_t pa_page; uint32_t gen; };

struct Core {
  Power power = Power::Off;
  uc_engine *uc = nullptr;
  uint64_t pc = 0;
  uint64_t ns = 0;         // this core's clock, emulated nanoseconds
  uint64_t target_ns = 0;  // end of the slice being run
  uint64_t pending = 0;    // instructions in the block now executing
  uint64_t block_pc = 0;   // a synchronous fault can interrupt it partway
  bool wfe_next = false;   // the block now executing ends in WFE/WFI
  bool in_run = false;
  bool clearing_exclusive = false;
  bool kill_pending = false;
  bool reset_pending = false;
  const char *kill_reason = nullptr;

  uint64_t retired = 0;
  uint64_t bus_accesses = 0;
  uint32_t boots = 0;

  // Generic timer (ARM ARM D11): the EL1 physical and virtual timers.
  uint64_t cntp_cval = 0, cntv_cval = 0, cntvoff = 0;
  uint32_t cntp_ctl = 0, cntv_ctl = 0, cntkctl = 0, cnthctl = 0;

  // An interrupt found pending and unmasked at a block boundary: the run
  // stops there and ccplex_run() takes it.
  bool irq_take = false;
  uint64_t irqs_taken = 0, syncs_taken = 0, smcs = 0;
  uint32_t xlat_gen = 1;     // bumped when TTBR/TCR/SCTLR change
  XlatEntry xlat_cache[1024]{};
  std::vector<std::unique_ptr<CodePage>> code_pages;
  uint64_t last_code_page = ~0ULL;
};

// Serial scheduling keeps MMIO dispatch and the GIC on the same core.
// Starting a second engine only prepares it, never recurses into execution.
Cluster cluster;
Core cores[GIC_NR_CPUS];
unsigned current_cpu = 0;
EmuState *g_state = nullptr;

bool held() { return (cluster.rst_cpug & (RST_CPU_MASK(0) | RST_SHARED)) != 0; }

// ---- Generic timer -------------------------------------------------------
//
// The A57s' system counter runs from the 19.2 MHz TSC on the Tegra X1 (the
// device tree's arch timer node says 19200000), so the count is the core's
// clock in those units: deterministic, like everything else here. Every
// access to the timer registers is answered from this model; QEMU's own
// timers never see one.
static constexpr uint64_t CNT_HZ = 19200000;

uint64_t cnt_from_ns(uint64_t ns) { return ns * 12 / 625; }
uint64_t cnt_now() {
  // CNT[P/V]CT sample one system counter. A sibling can begin its slice
  // behind the previous core, but a timekeeper migrating to it must never
  // interpret that skew as a wrap of the 56-bit architectural counter.
  cluster.counter = std::max(cluster.counter, cnt_from_ns(cores[current_cpu].ns));
  return cluster.counter;
}

uint64_t ns_of_cnt(uint64_t c) {
  return c > (UINT64_MAX - 11) / 625 ? UINT64_MAX : (c * 625 + 11) / 12;
}

// TMR10..13 count clk_m cycles at 19.2 MHz on this board. L4T programs
// 19199 for a 1 ms tick. Keep deadlines in cycles so that periodic reloads
// preserve the clock phase, even for periods shorter than one microsecond.
constexpr uint32_t TmrEnable = 1u << 31, TmrPeriodic = 1u << 30;
constexpr uint32_t TmrCount = 0x1FFFFFFF, TmrInterrupt = 1u << 30;
struct CpuTmr {
  uint32_t ptv = 0;
  uint64_t expiry = UINT64_MAX;
  bool pending = false;
  uint32_t period() const { return (ptv & TmrCount) + 1; }
};
CpuTmr cpu_tmr[4];
uint64_t tmr_clock = 0;

void cpu_tmrs_update(uint64_t now) {
  // A sibling starting its slice may still be behind the shared devices.
  if (now <= tmr_clock)
    return;
  tmr_clock = now;
  for (int i = 0; i < 4; i++) {
    CpuTmr &t = cpu_tmr[i];
    if (now < t.expiry)
      continue;
    t.pending = true;
    gic_set_spi(176 + i, true);
    if (t.ptv & TmrPeriodic) {
      uint64_t periods = 1 + (now - t.expiry) / t.period();
      t.expiry += periods * t.period();
    } else {
      t.ptv &= ~TmrEnable;
      t.expiry = UINT64_MAX;
    }
  }
}

void sync_bus_timers() {
  cpu_tmrs_update(g_bus_master == BUS_CPU0 ? cnt_now()
                                           : cnt_from_ns(g_state->emu_usec * 1000));
}

void timers_update() {
  Core &m = cores[current_cpu];
  uint64_t p = cnt_now(), v = p - m.cntvoff;
  cpu_tmrs_update(p);
  bool pt = (m.cntp_ctl & 1) && p >= m.cntp_cval;
  bool vt = (m.cntv_ctl & 1) && v >= m.cntv_cval;
  gic_set_ppi(GIC_PPI_PTIMER, pt && !(m.cntp_ctl & 2));
  gic_set_ppi(GIC_PPI_VTIMER, vt && !(m.cntv_ctl & 2));
}

// When the next unmasked timer fires on this core's clock, or UINT64_MAX.
uint64_t next_timer_ns() {
  Core &m = cores[current_cpu];
  uint64_t t = UINT64_MAX;
  for (const CpuTmr &c : cpu_tmr)
    if (!c.pending && (c.ptv & TmrEnable))
      t = std::min(t, ns_of_cnt(c.expiry));
  if ((m.cntp_ctl & 3) == 1)
    t = std::min(t, ns_of_cnt(m.cntp_cval));
  if ((m.cntv_ctl & 3) == 1) {
    uint64_t c = m.cntv_cval + m.cntvoff;
    if (c >= m.cntv_cval)            // no wrap
      t = std::min(t, ns_of_cnt(c));
  }
  return t;
}

// ---- EL1&0 stage-1 translation ---------------------------------------------
//
// The emulator's instruction peeks use a small direct-mapped cache. Fault
// diagnosis always re-reads the tables. Both support 4 KiB granules.
uint64_t cp_read(uc_engine *uc, uint32_t op0, uint32_t op1, uint32_t crn,
                 uint32_t crm, uint32_t op2) {
  uc_arm64_cp_reg r = {crn, crm, op0, op1, op2, 0};
  uc_reg_read(uc, UC_ARM64_REG_CP_REG, &r);
  return r.val;
}

void cp_write(uc_engine *uc, uint32_t op0, uint32_t op1, uint32_t crn,
              uint32_t crm, uint32_t op2, uint64_t val) {
  uc_arm64_cp_reg r = {crn, crm, op0, op1, op2, val};
  uc_reg_write(uc, UC_ARM64_REG_CP_REG, &r);
}

const uint8_t *host_ptr(uint64_t a, uint32_t len);

// A failed walk alone says nothing about the cause. Only set DFSC when a
// descriptor proves a translation or write-permission fault.
struct AbortCheck {
  bool write, user, fetch;
  uint32_t dfsc = 0;
};

bool walk_va(uc_engine *uc, uint64_t va, uint64_t *pa, AbortCheck *check = nullptr) {
  uint64_t sctlr = cp_read(uc, 3, 0, 1, 0, 0);
  if (!(sctlr & 1)) {
    *pa = va;
    return true;
  }
  uint64_t tcr = cp_read(uc, 3, 0, 2, 0, 2);
  bool hi = (va >> 55) & 1;
  uint64_t ttbr = hi ? cp_read(uc, 3, 0, 2, 0, 1) : cp_read(uc, 3, 0, 2, 0, 0);
  unsigned tsz = hi ? (tcr >> 16) & 0x3F : tcr & 0x3F;
  unsigned tg = hi ? (tcr >> 30) & 3 : (tcr >> 14) & 3;
  if ((hi && tg != 2) || (!hi && tg != 0))
    return false;                    // not a 4 KiB granule
  unsigned va_bits = 64 - tsz;
  if (va_bits < 25 || va_bits > 48)
    return false;
  if (check && (((hi ? ~va : va) >> va_bits) || (tcr & (1u << (hi ? 23 : 7))) ||
                (sctlr & (1u << 25)) || (cp_read(uc, 3, 4, 1, 1, 0) & 1)))
    return false;  // noncanonical/tagged, disabled TTBR, big endian or stage 2
  int levels = (int)(va_bits - 12 + 8) / 9;
  // Only the root can be a partial table. Its size controls both the TTBR
  // alignment and the number of bits selected from a high virtual address.
  unsigned root_bits = va_bits - 12 - 9 * (levels - 1);
  uint64_t index_mask = (1ULL << root_bits) - 1;
  uint64_t table = ttbr & 0x0000FFFFFFFFFFFFULL & ~((index_mask << 3) | 7);
  bool read_only = false, privileged = false, uxn = false, pxn = false;
  for (int lvl = 4 - levels; lvl <= 3; lvl++) {
    unsigned shift = 12 + 9 * (3 - lvl);
    uint64_t idx = (va >> shift) & index_mask;
    index_mask = 0x1FF;
    const uint8_t *p = host_ptr(table + idx * 8, 8);
    if (!p)
      return false;
    uint64_t d;
    memcpy(&d, p, 8);
    if (!(d & 1) || (!(d & 2) && (lvl == 0 || lvl == 3))) {
      if (check)
        check->dfsc = 4 + lvl;
      return false;
    }
    if (lvl == 3 || !(d & 2)) {
      uint64_t mask = (1ULL << shift) - 1;
      if (check) {
        // Avoid inferring a permission fault from an out-of-range PA, an
        // access flag fault or a malformed block. The A57 supports 44 bits.
        static constexpr unsigned pa_bits[] = {32, 36, 40, 42, 44};
        unsigned ips = (tcr >> 32) & 7;
        if (ips > 4 || ((d & 0x0000FFFFFFFFF000ULL) >> pa_bits[ips]) ||
            !(d & (1u << 10)) || (d & mask & ~0xFFFULL))
          return false;
        bool no_user = privileged || !(d & (1u << 6));
        bool no_exec = check->user ? uxn || (d & (1ULL << 54))
                                   : pxn || (d & (1ULL << 53));
        if ((check->user && no_user) || (check->fetch && no_exec) ||
            (check->write && (read_only || (d & (1u << 7))))) {
          check->dfsc = 12 + lvl;
          return false;
        }
      }
      *pa = (d & 0x0000FFFFFFFFF000ULL & ~mask) | (va & mask);
      return true;
    }
    read_only |= (d & (1ULL << 62)) != 0;  // APTable[1]
    privileged |= (d & (1ULL << 61)) != 0;
    uxn |= (d & (1ULL << 60)) != 0;
    pxn |= (d & (1ULL << 59)) != 0;
    table = d & 0x0000FFFFFFFFF000ULL;
  }
  return false;
}

bool va_to_pa(uc_engine *uc, uint64_t va, uint64_t *pa) {
  Core &m = cores[current_cpu];
  uint64_t page = va >> 12;
  XlatEntry &e = m.xlat_cache[page & 1023];
  if (e.gen == m.xlat_gen && e.va_page == page) {
    *pa = (e.pa_page << 12) | (va & 0xFFF);
    return true;
  }
  uint64_t p;
  if (!walk_va(uc, va & ~0xFFFULL, &p))
    return false;
  e = {page, p >> 12, m.xlat_gen};
  *pa = p | (va & 0xFFF);
  return true;
}

bool read_insn(uc_engine *uc, uint64_t va, uint32_t *insn) {
  uint64_t pa;
  if (!va_to_pa(uc, va, &pa))
    return false;
  const uint8_t *p = host_ptr(pa, 4);
  if (!p)
    return false;
  memcpy(insn, p, 4);
  return true;
}

// ---- Exception entry ---------------------------------------------------------
//
// Unicorn never delivers guest exceptions (see the reset-entry note), so the
// model takes them itself. AArch64 EL0t and EL1t use SP_EL0. Save that
// live SP and switch to the kernel stack before entering an EL1h vector.
enum ExcKind { EXC_SYNC = 0, EXC_IRQ = 1, EXC_FIQ = 2, EXC_SERROR = 3 };

bool take_exception(uc_engine *uc, uint64_t ret_pc, ExcKind kind,
                    uint32_t esr, uint64_t far) {
  uint64_t ps = 0, vbar = 0;
  uc_reg_read(uc, UC_ARM64_REG_PSTATE, &ps);
  unsigned el = (ps >> 2) & 3;
#ifndef CCPLEX_CPU_MMU
  if (!el) {
    printf("[ccplex] CPU%u EL0 exception entry needs Unicorn 2.1 or later\n", current_cpu);
    return false;
  }
#endif
  if ((ps & 0x10) || el > 1 || (el == 0 && (ps & 1))) {
    printf("[ccplex] CPU%u exception (kind %d, ESR 0x%08X) at PC=0x%llX from "
           "EL%u%c: unsupported origin, CPU%u halted\n",
           current_cpu, kind, esr, (unsigned long long)ret_pc, el,
           (ps & 1) ? 'h' : 't', current_cpu);
    fflush(stdout);
    return false;
  }
  uc_reg_read(uc, UC_ARM64_REG_VBAR_EL1, &vbar);
  if (!(ps & 1)) {
    uint64_t sp = 0, kernel_sp = 0;
    uc_reg_read(uc, UC_ARM64_REG_SP, &sp);
    uc_reg_read(uc, UC_ARM64_REG_SP_EL1, &kernel_sp);
    uc_reg_write(uc, UC_ARM64_REG_SP_EL0, &sp);
    uc_reg_write(uc, UC_ARM64_REG_SP, &kernel_sp);
  }
  uc_reg_write(uc, UC_ARM64_REG_ELR_EL1, &ret_pc);
  if (kind == EXC_SYNC) {
    uint64_t e = esr;
    uc_reg_write(uc, UC_ARM64_REG_ESR_EL1, &e);
    if ((esr >> 28) == 8 || (esr >> 28) == 9)
      uc_reg_write(uc, UC_ARM64_REG_FAR_EL1, &far);
  }
  uint64_t nps = (ps & 0xF0000000ULL) | 0x3C0 | 0x5;   // EL1h, DAIF masked
  uc_reg_write(uc, UC_ARM64_REG_PSTATE, &nps);
  // On Unicorn 2.1.3 a CP_REG write rebuilds cached translation flags.
  // It must follow the PSTATE write for the vector to execute at EL1.
  cp_write(uc, 3, 0, 4, 0, 0, ps);            // SPSR_EL1
  uint64_t group = el == 0 ? 0x400 : (ps & 1) ? 0x200 : 0;
  uint64_t vec = vbar + group + 0x80 * (uint64_t)kind;
  uc_reg_write(uc, UC_ARM64_REG_PC, &vec);
  return true;
}

uint64_t entry_vector() {
  return ((uint64_t)cluster.sb_rst_hi << 32) | (cluster.sb_rst_lo & ~1u);
}

bool entry_mapped(uint64_t a) {
  return !(a & 3) && ((a >= DRAM_BASE && a < DRAM_HIGH_BASE) ||
                      (g_state->dram_high_ptr && a >= DRAM_HIGH_BASE && a < DRAM_4G_END) ||
                      (a >= IRAM_BASE && a < IRAM_BASE + IRAM_SIZE));
}

const uint8_t *host_ptr(uint64_t a, uint32_t len) {
  // Valid for the identity map CPU0 runs with before (MMU off) and after
  // (the stub's 1 GiB identity blocks) enabling the MMU.
  if (a >= DRAM_BASE && a < DRAM_HIGH_BASE && len <= DRAM_HIGH_BASE - a)
    return g_state->dram_low_ptr + (a - DRAM_BASE);
  if (g_state->dram_high_ptr && a >= DRAM_HIGH_BASE && a < DRAM_4G_END && len <= DRAM_4G_END - a)
    return g_state->dram_high_ptr + (a - DRAM_HIGH_BASE);
  if (a >= IRAM_BASE && a <= IRAM_BASE + IRAM_SIZE - len)
    return g_state->iram_ptr + (a - IRAM_BASE);
  return nullptr;
}

// Everything the core needs to actually execute once released. Returns the
// first thing missing, or nullptr.
const char *boot_blocked(EmuState *state) {
  if (!cpu_rail_on(state)) {
    // A fault first: the registers may well say "on", and the reason has to
    // name what is actually wrong.
    if (const char *f = cpu_rail_fault(state)) {
      if (!strcmp(f, "vdd_cpu"))
        return "CPU rail has no output (fault: vdd_cpu, buck answers but does not deliver)";
      if (!strcmp(f, "max77812"))
        return "CPU rail has no output (fault: max77812 dead)";
      return "CPU rail has no output (fault: max77621_cpu dead)";
    }
    return state->pmic_otp.load() == 0x53
               ? "CPU rail off (MAX77812 EN_CTRL.EN_M4 clear)"
               : "CPU rail off (MAX77621 VOUT_EN / MAX77620 GPIO5 EN pin)";
  }
  if (!pmc_partition_on(POWER_RAIL_CRAIL)) return "CRAIL partition powergated";
  if (!pmc_partition_on(POWER_RAIL_C0NC))  return "C0NC partition powergated";
  if (!pmc_partition_on(POWER_RAIL_CE0))   return "CE0 partition powergated";
  if (!(cluster.clk_enb_v & (1u << CLK_V_CPUG))) return "CPUG clock disabled (CLK_ENB_V bit 0)";
  uint32_t src = CCLK_RUN_SRC(cluster.cclk_burst);
  if ((src == CCLK_SRC_PLLX_OUT0_LJ || src == CCLK_SRC_PLLX_OUT0) &&
      !(cluster.pllx_base & PLL_BASE_ENABLE))
    return "CCLK runs from PLLX but PLLX is disabled";
  if (!(cluster.clk_enb_v & (1u << CLK_V_MSELECT))) return "MSELECT clock disabled";
  if (!pcie_mselect_up())                     return "MSELECT still in reset";
  if (!(cluster.sb_rst_lo & SB_AA64_RST_AARCH64_MODE_EN))
    return "SB_AA64_RESET_LOW has no AArch64 vector (AArch32 CPU boot is not modelled)";
  if (!entry_mapped(entry_vector())) return "reset vector outside IRAM/DRAM";
  return nullptr;
}

void destroy_engine(Core &m) {
  m.code_pages.clear();
  m.last_code_page = ~0ULL;
  if (!m.uc)
    return;
  mmio_unmap_bus(m.uc);
  uc_close(m.uc);
  m.uc = nullptr;
}

void stop_core(unsigned id, const char *why) {
  Core &m = cores[id];
  if (m.power == Power::Off)
    return;
  if (m.in_run) {
    // The core is the one executing: it just wrote the register that stops
    // it. Finish the current access, then tear down once the run returns.
    m.kill_pending = true;
    m.kill_reason = why;
    uc_emu_stop(m.uc);
    return;
  }
  printf("[ccplex] CPU%u stopped (%s) after %llu instructions, %llu bus "
         "accesses\n", id, why, (unsigned long long)m.retired,
         (unsigned long long)m.bus_accesses);
  fflush(stdout);
  destroy_engine(m);
  m.power = Power::Off;
  gic_reset_cpu(id);
}

void stop_cluster(const char *why) {
  for (unsigned i = 0; i < GIC_NR_CPUS; ++i)
    stop_core(i, why);
}

// ---- Code rewritten by another engine ------------------------------------
//
// Stores to shared DRAM/IRAM by the BPMP or a sibling use another engine, so
// this engine's translation cache never hears of them: a stub loaded for a
// new job at the address of the last one would run the old one's code. A
// full flush before every slice cures that but costs tens of milliseconds a
// time (it walks the page descriptors of the whole 44-bit space), so instead
// the pages each core has executed from are remembered with a copy of their
// bytes, and before each slice any that changed have just their own
// translations dropped.
void note_code_page(uint64_t address) {
  Core &m = cores[current_cpu];
  if (m.code_pages.size() >= 256)
    return;
  uint64_t base;
  if (!va_to_pa(m.uc, address & ~0xFFFULL, &base))
    return;
  if (base == m.last_code_page)
    return;
  m.last_code_page = base;
  for (auto &p : m.code_pages)
    if (p->base == base)
      return;
  const uint8_t *src = host_ptr(base, 4096);
  if (!src)
    return;
  auto p = std::make_unique<CodePage>();
  p->base = base;
  p->version = g_state->writes.generation(src, 4096);
  memcpy(p->bytes, src, 4096);
  m.code_pages.push_back(std::move(p));
}

void drop_stale_code() {
  Core &m = cores[current_cpu];
  for (auto &p : m.code_pages) {
    const uint8_t *now = host_ptr(p->base, 4096);
    if (!now)
      continue;
    uint64_t version = g_state->writes.generation(now, 4096);
    if (version && p->version == version)
      continue;
    p->version = version;
    if (memcmp(now, p->bytes, 4096) == 0)
      continue;
    uc_ctl_remove_cache(m.uc, p->base, p->base + 4096);
    memcpy(p->bytes, now, 4096);
  }
}

void commit_pending() {
  Core &m = cores[current_cpu];
  m.ns += m.pending * NS_PER_INSN;
  m.retired += m.pending;
  m.pending = 0;
}

// Once per translated block, before it runs. Accounts the previous block
// (which has now fully executed), ends the slice when this core's clock reaches
// its target, and parks the core after a WFE/WFI. Stopping here means the
// block is NOT executed - Unicorn leaves PC on its first instruction - so
// the next slice picks it up again.
void hook_block(uc_engine *uc, uint64_t address, uint32_t size, void *) {
  Core &m = cores[current_cpu];
  if (m.clearing_exclusive) {
    if (address != CLEAR_EXCLUSIVE)
      uc_emu_stop(uc);
    return;
  }
  commit_pending();
  if (m.wfe_next) {
    // The block that just ran ended in WFE/WFI: the core sleeps until
    // something wakes it - an interrupt, which here means a timer firing or
    // a device line the GIC already holds. With neither in sight it sleeps
    // to the end of the slice and resumes, a spurious wake-up the
    // architecture allows and a `for(;;) wfe;` park loop turns straight back
    // into sleep. Without this that loop would spin through hundreds of
    // millions of instructions per emulated second.
    m.wfe_next = false;
    if (!gic_irq_pending()) {
      uint64_t wake = std::min(m.target_ns, next_timer_ns());
      if (g_state->display_deadline_us <= wake / 1000)
        wake = g_state->display_deadline_us * 1000;
      if (wake > m.ns)
        m.ns = wake;
    }
  }
  timers_update();
  g_state->emu_usec = m.ns / 1000;
  if (g_state->emu_usec >= g_state->display_deadline_us)
    display_tick(g_state);
  if (m.ns >= m.target_ns || m.kill_pending ||
      (cluster.clk_cpug & CPU_CLK_STP(current_cpu))) {
    uc_emu_stop(uc);
    return;
  }
  if (gic_irq_pending()) {
    uint64_t ps = 0;
    uc_reg_read(uc, UC_ARM64_REG_PSTATE, &ps);
    if (!(ps & (1u << 7))) {          // PSTATE.I clear: take it before this block
      m.irq_take = true;
      uc_emu_stop(uc);
      return;
    }
  }
  note_code_page(address);
  // Every A64 instruction is four bytes.
  m.block_pc = address;
  m.pending = size >= 4 ? size / 4 : 1;
  uint32_t last;
  if (read_insn(uc, address + size - 4, &last))
    m.wfe_next = (last == A64_WFE || last == A64_WFI);
}

// ---- System registers --------------------------------------------------------
//
// MRS/MSR of the generic timer are answered here (and skipped by Unicorn);
// writes to the translation registers also empty the emulator's VA cache.
bool is(const uc_arm64_cp_reg *r, uint32_t op0, uint32_t op1, uint32_t crn,
        uint32_t crm, uint32_t op2) {
  return r->op0 == op0 && r->op1 == op1 && r->crn == crn && r->crm == crm &&
         r->op2 == op2;
}

uint32_t hook_mrs(uc_engine *uc, uc_arm64_reg reg, const uc_arm64_cp_reg *r,
                  void *) {
  Core &m = cores[current_cpu];
  if (is(r, 3, 0, 0, 0, 5)) { // MPIDR_EL1: one cluster, Aff0 = core index
    uint64_t mpidr = 0x80000000u | current_cpu;
    if (reg != UC_ARM64_REG_XZR)
      uc_reg_write(uc, reg, &mpidr);
    return 1;
  }
  if (r->op0 != 3 || r->crn != 14)
    return 0;
  uint64_t p = cnt_now(), v = p - m.cntvoff, out;
  if (is(r, 3, 3, 14, 0, 0))      out = CNT_HZ;                    // CNTFRQ_EL0
  else if (is(r, 3, 3, 14, 0, 1)) out = p;                         // CNTPCT_EL0
  else if (is(r, 3, 3, 14, 0, 2)) out = v;                         // CNTVCT_EL0
  else if (is(r, 3, 3, 14, 2, 0)) out = (uint32_t)(m.cntp_cval - p);
  else if (is(r, 3, 3, 14, 2, 1)) out = m.cntp_ctl | (((m.cntp_ctl & 1) && p >= m.cntp_cval) ? 4 : 0);
  else if (is(r, 3, 3, 14, 2, 2)) out = m.cntp_cval;
  else if (is(r, 3, 3, 14, 3, 0)) out = (uint32_t)(m.cntv_cval - v);
  else if (is(r, 3, 3, 14, 3, 1)) out = m.cntv_ctl | (((m.cntv_ctl & 1) && v >= m.cntv_cval) ? 4 : 0);
  else if (is(r, 3, 3, 14, 3, 2)) out = m.cntv_cval;
  else if (is(r, 3, 0, 14, 1, 0)) out = m.cntkctl;                 // CNTKCTL_EL1
  else if (is(r, 3, 4, 14, 0, 3)) out = m.cntvoff;                 // CNTVOFF_EL2
  else if (is(r, 3, 4, 14, 1, 0)) out = m.cnthctl;                 // CNTHCTL_EL2
  else return 0;
  if (reg != UC_ARM64_REG_XZR)
    uc_reg_write(uc, reg, &out);
  return 1;
}

uint32_t hook_msr(uc_engine *uc, uc_arm64_reg reg, const uc_arm64_cp_reg *r,
                  void *) {
  Core &m = cores[current_cpu];
  (void)reg;
  (void)uc;
  if (r->op0 == 3 && r->op1 == 0 && ((r->crn == 2 && r->crm == 0 && r->op2 <= 2) ||
                                     (r->crn == 1 && r->crm == 0 && r->op2 == 0))) {
    m.xlat_gen++;                    // TTBR0/TTBR1/TCR/SCTLR_EL1
    return 0;
  }
  if (r->op0 != 3 || r->crn != 14)
    return 0;
  uint64_t p = cnt_now(), v = p - m.cntvoff, val = r->val;
  if (is(r, 3, 3, 14, 0, 0))      ;                                 // CNTFRQ: fixed
  else if (is(r, 3, 3, 14, 2, 0)) m.cntp_cval = p + (uint64_t)(int64_t)(int32_t)val;
  else if (is(r, 3, 3, 14, 2, 1)) m.cntp_ctl = val & 3;
  else if (is(r, 3, 3, 14, 2, 2)) m.cntp_cval = val;
  else if (is(r, 3, 3, 14, 3, 0)) m.cntv_cval = v + (uint64_t)(int64_t)(int32_t)val;
  else if (is(r, 3, 3, 14, 3, 1)) m.cntv_ctl = val & 3;
  else if (is(r, 3, 3, 14, 3, 2)) m.cntv_cval = val;
  else if (is(r, 3, 0, 14, 1, 0)) m.cntkctl = (uint32_t)val;
  else if (is(r, 3, 4, 14, 0, 3)) m.cntvoff = val;
  else if (is(r, 3, 4, 14, 1, 0)) m.cnthctl = (uint32_t)val;
  else return 0;
  timers_update();
  return 1;
}

// ---- PSCI (ARM DEN 0022), answered on SMC -------------------------------------
//
// The secure monitor prepares a new non-secure EL1 context. The target
// becomes ON synchronously and executes on its next scheduler turn.
bool start_core(EmuState *state, unsigned id, uint64_t entry,
                bool psci, uint64_t context);

// Mirror the monitor's per-core power transition in PMC_PWRGATE_STATUS.
// The usual PMC callback stops the core when the partition turns off.
void psci_power(unsigned id, bool on) {
  unsigned part = id ? POWER_RAIL_CE1 + id - 1 : POWER_RAIL_CE0;
  if (pmc_partition_on(part) != on)
    pmc_write(g_state, PMC_BASE + 0x30, (1u << 8) | part);
}

int cpu_on(uint64_t target, uint64_t entry, uint64_t context) {
  if (target >= GIC_NR_CPUS)
    return -2; // INVALID_PARAMETERS
  if (cores[target].power != Power::Off)
    return -4; // ALREADY_ON
  if (!entry_mapped(entry))
    return -9; // INVALID_ADDRESS
  if (!start_core(g_state, unsigned(target), entry, true, context))
    return -6; // INTERNAL_FAILURE
  cluster.rst_cpug &= ~RST_CPU_MASK(target);
  cluster.clk_cpug &= ~CPU_CLK_STP(target);
  psci_power(unsigned(target), true);
  return 0;
}

int affinity_info(uint64_t target, uint64_t level) {
  if (level > 3 || target >= GIC_NR_CPUS)
    return -2;
  // The only higher-level affinity domain contains the calling core.
  return level == 0 && cores[target].power == Power::Off ? 1 : 0;
}

void psci_call(uc_engine *uc) {
  Core &m = cores[current_cpu];
  uint64_t x0 = 0, x1 = 0, x2 = 0, x3 = 0, ret;
  uc_reg_read(uc, UC_ARM64_REG_X0, &x0);
  uc_reg_read(uc, UC_ARM64_REG_X1, &x1);
  uc_reg_read(uc, UC_ARM64_REG_X2, &x2);
  uc_reg_read(uc, UC_ARM64_REG_X3, &x3);
  uint32_t fid = (uint32_t)x0;
  if (!(fid & (1u << 30))) { // SMC32 arguments use W1..W3
    x1 = uint32_t(x1);
    x2 = uint32_t(x2);
    x3 = uint32_t(x3);
  }
  m.smcs++;
  switch (fid) {
  case 0x84000000: ret = 0x00010000; break;                   // PSCI_VERSION 1.0
  case 0x84000006: ret = 2; break;                            // MIGRATE_INFO_TYPE: none
  case 0x8400000A: {                                          // PSCI_FEATURES
    uint32_t q = (uint32_t)x1;
    ret = (q == 0x84000000 || q == 0x84000001 || q == 0xC4000001 ||
           q == 0x84000002 || q == 0x84000003 || q == 0xC4000003 ||
           q == 0x84000004 || q == 0xC4000004 || q == 0x84000006 ||
           q == 0x84000008 || q == 0x84000009 || q == 0x8400000A) ? 0 : (uint64_t)-1;
    break;
  }
  case 0x84000001: case 0xC4000001:                          // CPU_SUSPEND: a WFI
    m.wfe_next = true;
    ret = 0;
    break;
  case 0x84000003: case 0xC4000003: ret = cpu_on(x1, x2, x3); break;
  case 0x84000004: case 0xC4000004: ret = affinity_info(x1, x2); break;
  case 0x84000002:                                            // CPU_OFF
    cluster.rst_cpug |= RST_CPU_MASK(current_cpu);
    psci_power(current_cpu, false);
    if (m.kill_pending)
      m.kill_reason = "PSCI CPU_OFF";
    else
      stop_core(current_cpu, "PSCI CPU_OFF");
    return;
  case 0x84000008:                                            // SYSTEM_OFF
  case 0x84000009:                                            // SYSTEM_RESET
    cluster.rst_cpug |= RST_SHARED;
    stop_cluster(fid == 0x84000008 ? "PSCI SYSTEM_OFF" : "PSCI SYSTEM_RESET");
    return;
  default: {
    static uint32_t seen[32];
    static int nseen;
    bool known = false;
    for (int i = 0; i < nseen; i++)
      known |= seen[i] == fid;
    if (!known && nseen < 32) {
      seen[nseen++] = fid;
      printf("[ccplex] SMC 0x%08X (x1=0x%llX) not implemented, returns NOT_SUPPORTED\n",
             fid, (unsigned long long)x1);
      fflush(stdout);
    }
    ret = (uint64_t)-1;
    break;
  }
  }
  uc_reg_write(uc, UC_ARM64_REG_X0, &ret);
}

bool hook_unmapped(uc_engine *uc, uc_mem_type type, uint64_t address, int size,
                   int64_t value, void *) {
  (void)size;
  (void)value;
  uint64_t pc = 0;
  uc_reg_read(uc, UC_ARM64_REG_PC, &pc);
  // The peripheral band decodes everywhere on the APB/AHB: a register the
  // emulator does not model reads back what was written, as it does for the
  // BPMP. Undecoded space outside it (the PCIe apertures' holes, nothing at
  // all) still wedges the core.
  if (address >= 0x50000000 && address < 0x80000000 &&
      type != UC_MEM_FETCH_UNMAPPED) {
    static std::vector<uint64_t> told;
    uint64_t page = address & ~0xFFFULL;
    if (std::find(told.begin(), told.end(), page) == told.end() && told.size() < 512) {
      told.push_back(page);
      printf("[ccplex] CPU%u first access to unmodelled page 0x%08llX (PC=0x%llX)\n",
             current_cpu, (unsigned long long)page, (unsigned long long)pc);
      fflush(stdout);
    }
    return mmio_map_page(uc, g_state, page);
  }
  const char *kind = type == UC_MEM_FETCH_UNMAPPED   ? "fetch"
                     : type == UC_MEM_WRITE_UNMAPPED ? "write"
                                                     : "read";
  // Nothing decodes this address, so on silicon the transaction never
  // completes and the core waits on it for ever. Return false: the run ends
  // and the core is marked wedged, which is what the BPMP's watchdog on the
  // mailbox heartbeat is there to notice.
  printf("[ccplex] CPU%u %s of unmapped 0x%llX at PC=0x%llX: nothing answers, "
         "CPU%u wedged\n", current_cpu, kind, (unsigned long long)address,
         (unsigned long long)pc, current_cpu);
#ifdef CCPLEX_CPU_MMU
  // UC_TLB_CPU has already translated the address. Walking that physical
  // address as a VA could report a spurious guest translation failure.
  printf("[ccplex]   No physical backing for this bus address\n");
#else
  {
    uint64_t pa = 0;
    bool ok = walk_va(uc, address, &pa);
    printf("[ccplex]   SCTLR_EL1 %08llX TCR_EL1 %llX TTBR0 %llX TTBR1 %llX; walk %s 0x%llX\n",
           (unsigned long long)cp_read(uc, 3, 0, 1, 0, 0),
           (unsigned long long)cp_read(uc, 3, 0, 2, 0, 2),
           (unsigned long long)cp_read(uc, 3, 0, 2, 0, 0),
           (unsigned long long)cp_read(uc, 3, 0, 2, 0, 1), ok ? "->" : "failed",
           (unsigned long long)pa);
  }
#endif
  fflush(stdout);
  return false;
}

#ifdef CCPLEX_CPU_MMU
// UC_TLB_CPU reports EXCP_DATA_ABORT at the faulting PC, with architectural
// ESR and FAR still holding their previous values. Leave all writeback and
// address translation on retry to Unicorn.
bool data_abort(uc_engine *uc, uint64_t pc) {
  Core &m = cores[current_cpu];
  uint64_t ps = 0;
  uc_reg_read(uc, UC_ARM64_REG_PSTATE, &ps);
  bool user = (ps & 31) == 0;
  if (!user && (ps & 31) != 4 && (ps & 31) != 5)
    return false;
  uint32_t ec = user ? 0x24 : 0x25;
  m.xlat_gen++;
#ifdef UC_ARM64_HAS_PENDING_DATA_ABORT
  // Prefer the engine's pending exception, including its full syndrome.
  uint64_t far = 0;
  uint32_t esr = 0;
  if (uc_arm64_pending_data_abort(uc, &far, &esr) != UC_ERR_OK ||
      (esr >> 26) != ec)
    return false;
#else
  // Stock 2.1 lacks that query. Require an aligned integer access
  // with an unambiguous address and a fault proven by the guest tables.
  uint32_t insn;
  if (!read_insn(uc, pc, &insn))
    return false;
  unsigned rn = (insn >> 5) & 31;
  unsigned scale = insn >> 30;
  bool write = !(insn & (1u << 22));
  bool pair = false;
  int offset = 0;
  if ((insn & 0x3F800000u) == 0x39000000u) {        // STR/LDR unsigned offset
    offset = ((insn >> 10) & 4095) << scale;
  } else if ((insn & 0x3FA00000u) == 0x38000000u) { // unscaled, post/pre-index
    unsigned mode = (insn >> 10) & 3;
    if (mode == 2 || (mode && rn != 31 && rn == (insn & 31)))
      return false;                 // unprivileged or ambiguous writeback
    if (mode != 1) {
      offset = (insn >> 12) & 511;
      if (offset >= 256)
        offset -= 512;
    }
  } else if ((insn & 0x7E000000u) == 0x28000000u) { // STP/LDP, W or X
    unsigned mode = (insn >> 23) & 3;
    unsigned rt = insn & 31, rt2 = (insn >> 10) & 31;
    if (!mode || (!write && rt == rt2) ||
        (mode != 2 && rn != 31 && (rn == rt || rn == rt2)))
      return false;                 // non-temporal or unpredictable overlap
    pair = true;
    scale = 2 + (insn >> 31);
    if (mode != 1) {                // post-index uses the original base
      int imm = (insn >> 15) & 127;
      offset = (imm < 64 ? imm : imm - 128) * (1 << scale);
    }
  } else if ((insn & 0x3FFF7C00u) != 0x085F7C00u) { // LDXR/LDAXR, no offset
    return false;
  }
  // X29, X30 and SP are outside Unicorn's contiguous X0..X28 range.
  static constexpr int high_regs[] = {
      UC_ARM64_REG_X29, UC_ARM64_REG_X30, UC_ARM64_REG_SP};
  int reg = rn < 29 ? UC_ARM64_REG_X0 + (int)rn : high_regs[rn - 29];
  uint64_t base = 0;
  if (uc_reg_read(uc, reg, &base) != UC_ERR_OK || (rn == 31 && (base & 15)))
    return false;
  uint64_t far = base + offset;
  if (far & ((1u << scale) - 1))
    return false;
  AbortCheck check{write, user, false};
  uint64_t pa;
  if (walk_va(uc, far, &pa, &check)) {
    // Only the second element can have faulted. It must be on the next
    // page and the first element must have ordinary RAM backing.
    unsigned width = 1u << scale;
    if (!pair || (far & 4095) != 4096 - width || !host_ptr(pa, width))
      return false;
    far += width;
    if (walk_va(uc, far, &pa, &check))
      return false;
  }
  if (!check.dfsc)
    return false;                   // insufficient evidence
  uint32_t esr = (ec << 26) | (1u << 25) | (write << 6) | check.dfsc;
#endif
  if (!take_exception(uc, pc, EXC_SYNC, esr, far))
    return false;
  // The tail of the block (possibly a WFI) never ran. Account only the
  // retired prefix and charge a tick for the abort itself.
  m.pending = std::min(m.pending, (pc - m.block_pc) / 4);
  m.ns += NS_PER_INSN;
  m.wfe_next = false;
  m.syncs_taken++;
  return true;
}

bool instruction_abort(uc_engine *uc, uint64_t pc) {
  Core &m = cores[current_cpu];
  uint64_t ps = 0, pa;
  uc_reg_read(uc, UC_ARM64_REG_PSTATE, &ps);
  bool user = (ps & 31) == 0;
  AbortCheck check{false, user, true};
  if ((pc & 3) || walk_va(uc, pc, &pa, &check) || !check.dfsc)
    return false;
  uint32_t esr = ((user ? 0x20u : 0x21u) << 26) | (1u << 25) | check.dfsc;
  if (!take_exception(uc, pc, EXC_SYNC, esr, pc))
    return false;
  ++m.xlat_gen;
  ++m.syncs_taken;
  m.ns += NS_PER_INSN;
  m.wfe_next = false;
  return true;
}
#endif

void hook_intr(uc_engine *uc, uint32_t intno, void *) {
  Core &m = cores[current_cpu];
  if (m.clearing_exclusive) {
    uc_emu_stop(uc);
    return;
  }
  // Unicorn does not deliver guest exceptions (see the reset-entry note).
  // SMC is answered here (PSCI). BRK, undefined instructions and verified
  // data aborts enter EL1's vectors. Unknown exceptions stop the core.
  uint64_t pc = 0;
  uc_reg_read(uc, UC_ARM64_REG_PC, &pc);
  uint32_t insn = 0;
#ifdef CCPLEX_CPU_MMU
  if (intno == 4 && data_abort(uc, pc))
    return;
  if (intno == 3 && instruction_abort(uc, pc))
    return;
#endif
  if (intno == 2 && read_insn(uc, pc - 4, &insn) &&
      (insn & 0xFFE0001F) == 0xD4000001) {
    uint32_t esr = (0x15u << 26) | (1u << 25) | ((insn >> 5) & 0xFFFF);
    if (take_exception(uc, pc, EXC_SYNC, esr, 0)) {
      ++m.syncs_taken;
      return;
    }
  }
  if (intno == 13 || intno == 12) {             // EXCP_SMC (QEMU 5: 13)
    if (read_insn(uc, pc - 4, &insn) && (insn & 0xFFE0001F) == 0xD4000003) {
      psci_call(uc);
      return;
    }
  }
  if (intno == 11 && read_insn(uc, pc - 4, &insn) && (insn & 0xFFE0001F) == 0xD4000002) {
    uint64_t r = (uint64_t)-1;                  // HVC with no hypervisor
    uc_reg_write(uc, UC_ARM64_REG_X0, &r);
    return;
  }
  if (intno == 7 && read_insn(uc, pc, &insn) && (insn & 0xFFE0001F) == 0xD4200000) {
    uint32_t esr = (0x3Cu << 26) | (1u << 25) | ((insn >> 5) & 0xFFFF);
    m.syncs_taken++;
    if (take_exception(uc, pc, EXC_SYNC, esr, 0))
      return;
  }
  if (intno == 1) {                             // EXCP_UDEF
    m.syncs_taken++;
    if (read_insn(uc, pc, &insn))
      printf("[ccplex] CPU%u undefined instruction 0x%08X at PC=0x%llX, taken to EL1\n",
             current_cpu, insn, (unsigned long long)pc);
    if (take_exception(uc, pc, EXC_SYNC, (1u << 25), 0))
      return;
  }
  static const char *names[] = {"?", "UDEF", "SWI", "PREFETCH_ABORT",
                                "DATA_ABORT", "IRQ", "FIQ", "BKPT", "EXIT",
                                "KERNEL_TRAP", "HVC", "HYP_TRAP", "SMC"};
  printf("[ccplex] CPU%u took exception %u (%s) near PC=0x%llX; exception "
         "entry is not modelled, CPU%u halted\n", current_cpu, intno,
         intno < sizeof(names) / sizeof(names[0]) ? names[intno] : "?",
         (unsigned long long)pc, current_cpu);
  fflush(stdout);
  m.kill_pending = false;
  m.power = Power::Hung;
  uc_emu_stop(uc);
}

bool start_core(EmuState *state, unsigned id, uint64_t entry,
                bool psci, uint64_t context) {
  Core &m = cores[id];
  uc_engine *uc = nullptr;
  uc_err err = uc_open(UC_ARCH_ARM64, UC_MODE_ARM, &uc);
  if (err != UC_ERR_OK) {
    printf("[ccplex] cannot create the CPU%u engine: %s\n", id, uc_strerror(err));
    return false;
  }
  uc_ctl_set_cpu_model(uc, UC_CPU_ARM64_A57);
#ifdef CCPLEX_CPU_MMU
  // Translate through the guest's own page tables (the 2.1 default, set
  // explicitly): a kernel runs with its MMU on.
  uc_ctl_tlb_mode(uc, UC_TLB_CPU);
#endif

  // IRAM, DRAM and TZRAM are the same host memory the BPMP engine maps, so
  // a stub the BPMP copies into DRAM and the mailbox both cores poll are one
  // set of bytes. Stores from the other engine bypass this one's self-
  // modifying-code tracking, so ccplex_run() drops its translations before
  // every slice.
  err = uc_mem_map_ptr(uc, IRAM_BASE, IRAM_SIZE, UC_PROT_ALL, state->iram_ptr);
  if (err == UC_ERR_OK)
    err = uc_mem_map_ptr(uc, DRAM_BASE, DRAM_WINDOW_SIZE, UC_PROT_ALL,
                         state->dram_low_ptr);
  if (err == UC_ERR_OK && state->dram_high_ptr)
    err = uc_mem_map_ptr(uc, DRAM_HIGH_BASE, DRAM_WINDOW_SIZE, UC_PROT_ALL,
                         state->dram_high_ptr);
  if (err == UC_ERR_OK)
    err = uc_mem_map(uc, RESET_TRAMPOLINE, 0x1000, UC_PROT_READ | UC_PROT_EXEC);
  if (err != UC_ERR_OK) {
    printf("[ccplex] cannot map CPU%u memory: %s\n", id, uc_strerror(err));
    uc_close(uc);
    return false;
  }
  mmio_map_bus(uc, state);
  uc_mem_write(uc, RESET_TRAMPOLINE, &A64_ERET, sizeof(A64_ERET));
  uc_mem_write(uc, CLEAR_EXCLUSIVE, &A64_CLREX, sizeof(A64_CLREX));
  state->writes.physical(RESET_TRAMPOLINE, sizeof(A64_ERET));
  track_cpu_stores(uc, state->writes, state->dram_high_ptr != nullptr);

  // Enter through the private ERET trampoline in both cases. CPU_ON gets
  // a fresh non-secure AArch64 context, equivalent to a firmware handoff.
  uint64_t v = PSTATE_EL3H_DAIF;
  uc_reg_write(uc, UC_ARM64_REG_PSTATE, &v);
  cp_write(uc, 3, 6, 4, 0, 0, psci ? PSTATE_EL1H_DAIF : PSTATE_EL3H_DAIF);
  cp_write(uc, 3, 6, 4, 0, 1, entry);                   // ELR_EL3
  cp_write(uc, 3, 6, 1, 1, 0, psci ? 0x431 : 0);        // SCR_EL3.RW, NS
  uc_reg_write(uc, UC_ARM64_REG_ELR_EL1, &entry);
  if (psci) {
    cp_write(uc, 3, 4, 1, 1, 0, 1u << 31);             // HCR_EL2.RW
    cp_write(uc, 3, 0, 1, 0, 0, 0x30C50830);           // SCTLR_EL1, MMU off
    uc_reg_write(uc, UC_ARM64_REG_X0, &context);
    gic_reset_cpu(id);
  }

  uc_hook h_block, h_unmapped, h_intr, h_mrs, h_msr;
  uc_hook_add(uc, &h_block, UC_HOOK_BLOCK, (void *)hook_block, nullptr, 1, 0);
  uc_hook_add(uc, &h_unmapped, UC_HOOK_MEM_UNMAPPED, (void *)hook_unmapped,
              nullptr, 1, 0);
  uc_hook_add(uc, &h_intr, UC_HOOK_INTR, (void *)hook_intr, nullptr, 1, 0);
  uc_hook_add(uc, &h_mrs, UC_HOOK_INSN, (void *)hook_mrs, nullptr, 1, 0,
              UC_ARM64_INS_MRS);
  if (!getenv("RCM_EMU_NO_MSR_HOOK"))
    uc_hook_add(uc, &h_msr, UC_HOOK_INSN, (void *)hook_msr, nullptr, 1, 0,
                UC_ARM64_INS_MSR);
  unsigned boots = m.boots;
  m = Core{};
  m.boots = boots + 1;
  m.cnthctl = psci ? 3 : 0;
  m.uc = uc;
  m.pc = RESET_TRAMPOLINE;
  m.ns = psci ? cores[current_cpu].ns + cores[current_cpu].pending * NS_PER_INSN
              : state->emu_usec * 1000;
  m.power = Power::Running;
  // Released from a BPMP register write: end the BPMP's batch at the next
  // block so CPU0's first slice starts now, not up to a batch (~10 ms) later.
  if (g_bus_master == BUS_BPMP)
    bpmp_yield();
  printf("[ccplex] CPU%u released: AArch64 EL%u, MMU off, entry 0x%08llX "
         "(boot #%u)\n", id, psci ? 1u : 3u, (unsigned long long)entry, m.boots);
  fflush(stdout);
  return true;
}

void try_release(EmuState *state) {
  const char *why = boot_blocked(state);
  if (why) {
    // On silicon the core would never run and nothing would say why. Name
    // it, once per distinct reason, so a payload that got the sequence wrong
    // learns what it got wrong.
    if (why != cluster.last_refusal)
      printf("[ccplex] CPU0 released from reset but cannot run: %s\n", why);
    cluster.last_refusal = why;
    fflush(stdout);
    return;
  }
  cluster.last_refusal = nullptr;
  start_core(state, 0, entry_vector(), false, 0);
}

// Out of reset but refused: on silicon the core simply starts the moment the
// last missing piece (clock, partition, rail, vector) arrives, so every such
// change looks again.
void maybe_release(EmuState *state) {
  if (cores[0].power == Power::Off && !held() && state)
    try_release(state);
}

} // namespace

// ==========================================================================

void ccplex_reset(EmuState *state) {
  Core &m = cores[current_cpu];
  g_state = state;
  if (m.in_run) {
    // A reset from inside an A57 slice: defer the teardown to the end
    // of the run.
    m.kill_pending = true;
    m.reset_pending = true;
    m.kill_reason = "SoC reset";
    uc_emu_stop(m.uc);
    return;
  }
  for (auto &c : cores) {
    destroy_engine(c);
    auto boots = c.boots;
    c = Core{};
    c.boots = boots;
  }
  for (auto &timer : cpu_tmr)
    timer = CpuTmr{};
  tmr_clock = 0;
  cluster = Cluster{};
  current_cpu = 0;
  gic_reset();
}

void ccplex_car_write(EmuState *state, uint32_t offset, uint32_t val) {
  switch (offset) {
  case CAR_CCLK_BURST_POLICY: cluster.cclk_burst = val; maybe_release(state); break;
  case CAR_PLLX_BASE:         cluster.pllx_base = val;  maybe_release(state); break;
  case CAR_CLK_OUT_ENB_V:     cluster.clk_enb_v = val;  maybe_release(state); break;
  case CAR_CLK_ENB_V_SET:     cluster.clk_enb_v |= val; maybe_release(state); break;
  case CAR_CLK_ENB_V_CLR:
    cluster.clk_enb_v &= ~val;
    if (val & (1u << CLK_V_CPUG)) {
      for (unsigned i = 0; i < GIC_NR_CPUS; ++i) {
        auto &c = cores[i];
        if (c.power == Power::Running) {
          printf("[ccplex] CPUG clock gated under a running CPU%u - core frozen\n", i);
          c.power = Power::Hung;
          if (c.in_run)
            uc_emu_stop(c.uc);
        }
      }
    }
    break;
  case CAR_RST_CPUG_CMPLX_SET:
  case CAR_RST_CPU_CMPLX_SET:
    cluster.rst_cpug |= val;
    for (unsigned i = 0; i < GIC_NR_CPUS; ++i)
      if (val & (RST_CPU_MASK(i) | RST_SHARED))
        stop_core(i, "held in reset");
    break;
  case CAR_CLK_CPUG_CMPLX:     cluster.clk_cpug = val;   break;
  case CAR_CLK_CPUG_CMPLX_SET: cluster.clk_cpug |= val;  break;
  case CAR_CLK_CPUG_CMPLX_CLR: cluster.clk_cpug &= ~val; break;
  case CAR_RST_CPUG_CMPLX_CLR:
  case CAR_RST_CPU_CMPLX_CLR: {
    bool was_held = held();
    cluster.rst_cpug &= ~val;
    if (was_held && !held() && cores[0].power == Power::Off)
      try_release(state);
    break;
  }
  default:
    break;
  }
}

bool ccplex_car_read(uint32_t offset, uint32_t *out) {
  switch (offset) {
  case CAR_CLK_OUT_ENB_V:
    *out = cluster.clk_enb_v;
    return true;
  case CAR_RST_CPUG_CMPLX_SET:
  case CAR_RST_CPUG_CMPLX_CLR:
  case CAR_RST_CPU_CMPLX_SET:
  case CAR_RST_CPU_CMPLX_CLR:
    *out = cluster.rst_cpug;
    return true;
  case CAR_CLK_CPUG_CMPLX:
  case CAR_CLK_CPUG_CMPLX_SET:
  case CAR_CLK_CPUG_CMPLX_CLR:
    *out = cluster.clk_cpug;
    return true;
  default:
    return false;
  }
}

uint32_t ccplex_sb_read(uint32_t offset) {
  switch (offset) {
  case SB_CSR:             return cluster.sb_csr;
  case SB_AA64_RESET_LOW:  return cluster.sb_rst_lo;
  case SB_AA64_RESET_HIGH: return cluster.sb_rst_hi;
  default:                 return 0;
  }
}

void ccplex_sb_write(EmuState *state, uint32_t offset, uint32_t val) {
  switch (offset) {
  case SB_CSR:
    // NS_RST_VEC_WR_DIS (bit 1) is sticky until reset. It only locks out
    // non-secure writers, and the vector write below does not check it.
    cluster.sb_csr |= val;
    break;
  case SB_AA64_RESET_LOW:  cluster.sb_rst_lo = val; maybe_release(state); break;
  case SB_AA64_RESET_HIGH: cluster.sb_rst_hi = val & 0xFFF; maybe_release(state); break;
  default: break;
  }
}

void ccplex_partition_changed(EmuState *state, int part, bool on) {
  if (on) {
    maybe_release(state);
    return;
  }
  if (part == POWER_RAIL_CRAIL) stop_cluster("CRAIL partition powergated");
  if (part == POWER_RAIL_C0NC)  stop_cluster("C0NC partition powergated");
  if (part == POWER_RAIL_CE0)   stop_core(0, "CE0 partition powergated");
  if (part >= POWER_RAIL_CE1 && part <= POWER_RAIL_CE1 + 2)
    stop_core(1 + part - POWER_RAIL_CE1, "CE partition powergated");
}

void ccplex_rail_changed(EmuState *state) {
  if (!cpu_rail_on(state))
    stop_cluster(cpu_rail_fault(state) ? "CPU rail lost its output (fault injected)"
                                       : "CPU rail switched off");
  else
    maybe_release(state);
}

void ccplex_preconditions_changed(EmuState *state) { maybe_release(state); }

void ccplex_bus_tick(EmuState *state) {
  Core &m = cores[current_cpu];
  m.ns += NS_PER_BUS_ACCESS;
  m.bus_accesses++;
  state->emu_usec = m.ns / 1000;
  // Any core can program and sample a shared timer within one parked BPMP
  // slice. Make its status visible before dispatching that bus access.
  if (state->emu_usec >= state->bpmp_events.deadline())
    bpmp_tick(state);
}

uint64_t ccplex_now_us() { return cores[current_cpu].ns / 1000; }

void ccplex_tmr_write(uint32_t off, uint32_t val) {
  if (off < 0x90 || off >= 0xB0 || (off & 3))
    return;
  sync_bus_timers();
  int id = (off - 0x90) / 8;
  CpuTmr &t = cpu_tmr[id];
  if (off & 4) {                          // PCR, W1C
    if (val & TmrInterrupt) {
      t.pending = false;
      gic_set_spi(176 + id, false);
    }
    return;
  }
  t.ptv = val & (TmrEnable | TmrPeriodic | TmrCount);
  t.expiry = t.ptv & TmrEnable ? tmr_clock + t.period() : UINT64_MAX;
}

uint32_t ccplex_tmr_read(uint32_t off) {
  if (off < 0x90 || off >= 0xB0 || (off & 3))
    return 0;
  sync_bus_timers();
  const CpuTmr &t = cpu_tmr[(off - 0x90) / 8];
  if (!(off & 4))
    return t.ptv;
  uint32_t pcv = t.ptv & TmrEnable ? uint32_t(t.expiry - tmr_clock - 1) : 0;
  return pcv | (t.pending ? TmrInterrupt : 0);
}

bool ccplex_cpu0_running() { return cores[0].power == Power::Running; }

bool ccplex_any_running() {
  for (const Core &c : cores)
    if (c.power == Power::Running)
      return true;
  return false;
}

// Each Unicorn engine has a private exclusive monitor. A sibling can write
// a value and restore it between LDXR and STXR, defeating a value comparison.
// Conservatively discard the reservation on a switch. A guest retry loop
// can tolerate a spurious failure and uninterrupted pairs stay on the fast path.
static bool clear_exclusive(Core &m) {
  uc_engine *uc = m.uc;
  uint64_t ps = 0, end = 0;
  uc_reg_read(uc, UC_ARM64_REG_PSTATE, &ps);
#ifdef CCPLEX_CPU_MMU
  // The private page has no mapping in a guest's stage-1 tables. Use EL3
  // for just CLREX. A CP_REG write refreshes Unicorn's cached PSTATE flags.
  uint64_t sctlr = cp_read(uc, 3, 6, 1, 0, 0);
  uint64_t masked = PSTATE_EL3H_DAIF;
  uc_reg_write(uc, UC_ARM64_REG_PSTATE, &masked);
  cp_write(uc, 3, 6, 1, 0, 0, sctlr & ~1ULL);
  if (sctlr & 1)
    uc_ctl_flush_tlb(uc);
#endif
  m.clearing_exclusive = true;
  uc_err err = uc_emu_start(uc, CLEAR_EXCLUSIVE, CLEAR_EXCLUSIVE + 4, 0, 0);
  m.clearing_exclusive = false;
  uc_reg_read(uc, UC_ARM64_REG_PC, &end);
#ifdef CCPLEX_CPU_MMU
  uc_reg_write(uc, UC_ARM64_REG_PSTATE, &ps);
  cp_write(uc, 3, 6, 1, 0, 0, sctlr);
  if (sctlr & 1)
    uc_ctl_flush_tlb(uc);
#endif
  uc_reg_write(uc, UC_ARM64_REG_PC, &m.pc);
  return err == UC_ERR_OK && end == CLEAR_EXCLUSIVE + 4;
}

static void run_core(EmuState *state, unsigned id, uint64_t target) {
  Core &m = cores[id];
  if (m.power != Power::Running || m.ns >= target)
    return;
  if (cluster.clk_cpug & CPU_CLK_STP(id)) {
    m.ns = target;
    return;
  }
  current_cpu = id;
  gic_select_cpu(id);
  if (cluster.last_cpu != id && m.retired && !clear_exclusive(m)) {
    printf("[ccplex] CPU%u failed to clear its exclusive monitor\n", id);
    m.power = Power::Hung;
    return;
  }

  // BUS_CPU0 identifies any CCPLEX master. The selected engine supplies
  // its local time to MMIO, then restores the BPMP's time after its slice.
  uint64_t bpmp_usec = state->emu_usec;
  BusMaster prev = g_bus_master;
  g_bus_master = BUS_CPU0;
  state->emu_usec = m.ns / 1000;
  m.target_ns = target;
  m.in_run = true;

  // The ADSP and sibling A57s can modify code even with the BPMP parked.
  if (!state->bpmp_halted || adsp_running() || cluster.last_cpu != id)
    drop_stale_code();
  cluster.last_cpu = id;

  // `until` is an address an A64 PC can never hold (it is not 4-aligned).
  // 0 would make a branch to address 0 end every slice before it starts.
  uc_err err;
  for (;;) {
    err = uc_emu_start(m.uc, m.pc, ~0ULL, 0, 0);
    commit_pending();
    uc_reg_read(m.uc, UC_ARM64_REG_PC, &m.pc);
    if (err != UC_ERR_OK || m.kill_pending || m.power != Power::Running || !m.irq_take)
      break;
    // An interrupt was pending and unmasked at the block that starts at PC:
    // take it there, then carry on with the slice from the vector.
    m.irq_take = false;
    m.irqs_taken++;
    if (!take_exception(m.uc, m.pc, EXC_IRQ, 0, 0)) {
      m.power = Power::Hung;
      break;
    }
    uc_reg_read(m.uc, UC_ARM64_REG_PC, &m.pc);
    if (m.ns >= m.target_ns)
      break;
  }
  m.in_run = false;
  g_bus_master = prev;
  state->emu_usec = bpmp_usec;

  // RCM_EMU_CPU0_PROFILE=1: one line every second of real time with where
  // CPU0 is, how much it ran and how many interrupts it took - enough to
  // tell a hung kernel from a slow one.
  {
    static int prof = -1;
    static uint64_t last_wall = 0, last_ret = 0;
    if (prof < 0)
      prof = getenv("RCM_EMU_CPU0_PROFILE") ? 1 : 0;
    if (prof && !id) {
      uint64_t wall = (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::steady_clock::now().time_since_epoch()).count();
      if (wall - last_wall >= 1000) {
        last_wall = wall;
        printf("[cpu0prof] t=%llu us pc=0x%llX retired=%llu (+%llu) irqs=%llu syncs=%llu smcs=%llu gic=%d\n",
               (unsigned long long)(m.ns / 1000), (unsigned long long)m.pc,
               (unsigned long long)m.retired, (unsigned long long)(m.retired - last_ret),
               (unsigned long long)m.irqs_taken, (unsigned long long)m.syncs_taken,
               (unsigned long long)m.smcs, gic_highest_pending());
        last_ret = m.retired;
        char g27[160];
        gic_describe(GIC_PPI_VTIMER, g27, sizeof(g27));
        printf("[cpu0prof]   vtimer ctl %u cval %llu cnt %llu; %s\n", m.cntv_ctl,
               (unsigned long long)m.cntv_cval, (unsigned long long)(cnt_now() - m.cntvoff), g27);
        fflush(stdout);
      }
    }
  }

  if (m.kill_pending) {
    m.kill_pending = false;
    const char *why = m.kill_reason ? m.kill_reason : "stopped";
    stop_core(id, why);
    if (m.reset_pending)
      ccplex_reset(state);
    return;
  }
  if (err != UC_ERR_OK && m.power == Power::Running) {
    printf("[ccplex] CPU%u wedged at PC=0x%llX: %s\n", id,
           (unsigned long long)m.pc, uc_strerror(err));
    fflush(stdout);
    m.power = Power::Hung;
  }
}

void ccplex_run(EmuState *state, uint64_t until_us) {
  for (unsigned i = 0; i < GIC_NR_CPUS; ++i) {
    if (state->lp0.sleeping || state->reboot_requested || !state->running)
      break;
    run_core(state, i, until_us * 1000);
  }
  current_cpu = 0;
  gic_select_cpu(0);
}
