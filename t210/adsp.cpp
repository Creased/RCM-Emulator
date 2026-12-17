#include "adsp.h"
#include "agic.h"
#include "bpmp.h"
#include "../emu_state.h"

#include <algorithm>
#include <cstdio>
#include <unordered_map>
#include <vector>
#include <unicorn/unicorn.h>

namespace {
constexpr uint32_t Vectors = AMC_BASE + 0x700;
constexpr uint32_t Mailbox = AMISC_BASE + 0x58;
constexpr uint32_t SharedSemaphore = AMISC_BASE + 0x1C;
constexpr uint32_t SharedSemaphoreSet = AMISC_BASE + 0x20;
constexpr uint32_t SharedSemaphoreClear = AMISC_BASE + 0x24;
constexpr uint32_t Private = 0x00C00000;
constexpr uint32_t Page = 4096;

struct Adsp {
  uc_engine *uc = nullptr;
  EmuState *state = nullptr;
  bool clock = false, reset = true, faulted = false, invalidate = false;
  uint64_t now = 0, tsc = 0;
  bool low = false;
  uint32_t regs[0x4000 / 4] = {};
  std::unordered_map<uint32_t, uint8_t *> shared;
} dsp;

uint32_t &reg(uint32_t address) {
  return dsp.regs[(address - AMISC_BASE) / 4];
}

uint32_t read_reg(EmuState *state, uint32_t a, unsigned size, bool local) {
  if (a - AGICD_BASE < Page)
    return agic_dist_read(local, a - AGICD_BASE, size);
  if (a - AGICC_BASE < Page)
    return agic_cpu_read(local, a - AGICC_BASE);
  if (a - AMISC_BASE >= sizeof(dsp.regs))
    return 0;
  if (a == AMISC_BASE + 0x48) {
    // Two reads sample one 19.2 MHz counter, high word first.
    dsp.low = !dsp.low;
    if (dsp.low)
      dsp.tsc = state->emu_usec * 96 / 5;
    return dsp.low ? uint32_t(dsp.tsc >> 32) : uint32_t(dsp.tsc);
  }
  if (a == AMISC_BASE + 0x4C)
    return uint32_t(dsp.low) << 31;
  if ((a & ~3u) == SharedSemaphoreSet || (a & ~3u) == SharedSemaphoreClear)
    return 0; // command strobes
  return reg(a) >> (8 * (a & 3));
}

void write_reg(uint32_t a, unsigned size, uint32_t value, bool local) {
  if (a - AGICD_BASE < Page)
    return agic_dist_write(a - AGICD_BASE, size, value);
  if (a - AGICC_BASE < Page)
    return agic_cpu_write(local, a - AGICC_BASE, value);
  if (a - AMISC_BASE >= sizeof(dsp.regs) || (a & 3) + size > 4)
    return;
  const unsigned shift = (a & 3) * 8;
  uint32_t mask = (size == 4 ? ~0u : (1u << (size * 8)) - 1) << shift;
  if ((a & ~3u) == SharedSemaphoreSet || (a & ~3u) == SharedSemaphoreClear) {
    uint32_t bits = (value << shift) & mask & 0xFF;
    if ((a & ~3u) == SharedSemaphoreSet)
      reg(SharedSemaphore) |= bits;
    else
      reg(SharedSemaphore) &= ~bits;
    return;
  }
  if ((a & ~3u) == SharedSemaphore)
    mask &= 0xFF;
  uint32_t old = reg(a);
  reg(a) = (old & ~mask) | ((value << shift) & mask);
  if (a - Mailbox < 16 && ((old ^ reg(a)) & (1u << 31)))
    agic_mailbox((a - Mailbox) / 4, reg(a) >> 31);
  if (a - Vectors < 64 && dsp.uc)
    uc_mem_write(dsp.uc, (a - Vectors) & ~3u, &reg(a), 4);
}

// A9 private GIC aliases and the host-visible APE aperture share one model.
struct Window {
  uint32_t base, size, alias;
};
Window windows[] = {
    {AMISC_BASE, 0x2000, AMISC_BASE}, {AMC_BASE, Page, AMC_BASE},
    {AGICD_BASE, 0x2000, AGICD_BASE}, {Private, Page, AGICC_BASE - 0x100},
    {Private + Page, Page, AGICD_BASE}};

uint64_t local_read(uc_engine *, uint64_t off, unsigned size, void *p) {
  auto &w = *static_cast<Window *>(p);
  if (w.base == Private && (off < 0x100 || off >= 0x200))
    return 0;
  return read_reg(dsp.state, w.alias + off, size, true);
}
void local_write(uc_engine *, uint64_t off, unsigned size, uint64_t v, void *p) {
  auto &w = *static_cast<Window *>(p);
  if (w.base == Private && (off < 0x100 || off >= 0x200))
    return;
  write_reg(w.alias + off, size, uint32_t(v), true);
}

// Resolve the actual access first so MC_ERR_ADR includes the byte offset.
// Only grant the other permission if it aliases the same physical page.
bool shared_page(uc_engine *uc, uc_mem_type type, uint64_t address, int size,
                 int64_t, void *) {
  const bool store = type == UC_MEM_WRITE_UNMAPPED || type == UC_MEM_WRITE_PROT;
  auto &dma = dsp.state->dma;
  if (address > UINT32_MAX || size <= 0 ||
      (address < DRAM_BASE && !dma.translated(DmaClient::Ape, store)))
    return false;
  std::vector<uint8_t *> pages;
  if (!dma.map_pages(DmaClient::Ape, address, size, store, pages))
    return false;
  uint32_t page = uint32_t(address) & ~(Page - 1);
  for (auto *ram : pages) {
    // One A9 address cannot be backed by two different physical addresses
    // for read and write. Stop on such a split instead of using a wrong page.
    if (dsp.shared.count(page))
      return false;
    bool both = dma.aliases_page(DmaClient::Ape, page, !store, ram);
    uint32_t prot = store ? UC_PROT_WRITE : UC_PROT_READ | UC_PROT_EXEC;
    if (both)
      prot = UC_PROT_ALL;
    if (uc_mem_map_ptr(uc, page, Page, prot, ram) != UC_ERR_OK)
      return false;
    dsp.shared.emplace(page, ram);
    if (store)
      dsp.state->writes.host(ram, Page);
    page += Page;
  }
  return true;
}

void track_store(uc_engine *, uc_mem_type, uint64_t address, int size, int64_t, void *) {
  if (size <= 0)
    return;
  for (uint64_t p = address & ~uint64_t(Page - 1); p < address + size; p += Page) {
    auto it = dsp.shared.find(uint32_t(p));
    if (it != dsp.shared.end())
      dsp.state->writes.host(it->second, Page);
  }
}

bool start_engine(EmuState *state) {
  auto &uc = dsp.uc;
  dsp.state = state;
  if (uc_open(UC_ARCH_ARM, UC_MODE_ARM, &uc) != UC_ERR_OK ||
      uc_ctl_set_cpu_model(uc, UC_CPU_ARM_CORTEX_A9) != UC_ERR_OK ||
      uc_mem_map(uc, 0, Page, UC_PROT_READ | UC_PROT_EXEC) != UC_ERR_OK ||
      uc_mem_write(uc, 0, &reg(Vectors), 64) != UC_ERR_OK ||
      uc_mem_map(uc, 0x00400000, 0x800000, UC_PROT_ALL) != UC_ERR_OK)
    return false;
  for (auto &w : windows)
    if (uc_mmio_map(uc, w.base, w.size, local_read, &w, local_write, &w) != UC_ERR_OK)
      return false;

  uc_hook hook;
  uint32_t svc = 0x1D3; // reset to ARM SVC with A, I and F masked
  if (uc_reg_write(uc, UC_ARM_REG_CPSR, &svc) != UC_ERR_OK ||
      uc_hook_add(uc, &hook, UC_HOOK_MEM_UNMAPPED | UC_HOOK_MEM_PROT,
                  (void *)shared_page, nullptr, 1, 0) != UC_ERR_OK)
    return false;
  if (state->writes.active() &&
      uc_hook_add(uc, &hook, UC_HOOK_MEM_WRITE, (void *)track_store, nullptr, 1, 0)
          != UC_ERR_OK)
    return false;
  std::printf("[adsp] Cortex-A9 released at EVP reset vector\n");
  return true;
}

void take_irq(uint32_t &pc, uint32_t &cpsr) {
  if ((cpsr & 0x80) || !agic_irq())
    return;
  // Switch to IRQ mode before accessing the banked SPSR and LR.
  uint32_t irq = (cpsr & ~0x0700FE3Fu) | 0x92; // ARM, little endian, clear IT
  uint32_t lr = pc + 4;
  uc_reg_write(dsp.uc, UC_ARM_REG_CPSR, &irq);
  uc_reg_write(dsp.uc, UC_ARM_REG_SPSR, &cpsr);
  uc_reg_write(dsp.uc, UC_ARM_REG_LR, &lr);
  pc = 0x18;
  cpsr = irq;
}
} // namespace

uint32_t adsp_read(EmuState *state, uint32_t address, unsigned size) {
  return read_reg(state, address, size, false);
}
void adsp_write(EmuState *, uint32_t address, unsigned size, uint32_t val) {
  write_reg(address, size, val, false);
}

void adsp_reset() {
  if (dsp.uc)
    uc_close(dsp.uc);
  dsp = Adsp{};
  reg(AMISC_BASE + 4) = 0xE0800000;
  reg(AMISC_BASE + 8) = Private;
  reg(AMISC_BASE + 12) = 0x02000000;
  reg(AMISC_BASE + 16) = Private + 0x2000;
  agic_reset();
}

bool adsp_running() {
  return dsp.clock && !dsp.reset && dsp.uc && !dsp.faulted;
}

void adsp_set_lines(EmuState *state, bool clock, bool reset) {
  if (reset && !dsp.reset)
    adsp_reset();
  bool resume = clock && !reset && (!dsp.clock || dsp.reset);
  dsp.clock = clock;
  dsp.reset = reset;
  if (!resume || dsp.faulted)
    return;
  dsp.now = state->emu_usec;
  if (!dsp.uc && reg(Vectors) && !start_engine(state)) {
    std::fprintf(stderr, "[adsp] unable to start Cortex-A9\n");
    dsp.faulted = true;
  }
  if (adsp_running())
    bpmp_yield();
}

void adsp_invalidate() {
  dsp.invalidate = !dsp.shared.empty();
}

void adsp_run(EmuState *state, uint64_t until_us) {
  if (!adsp_running() || until_us <= dsp.now || !state->running ||
      state->reboot_requested || state->lp0.sleeping)
    return;
  if (dsp.invalidate) {
    for (auto &p : dsp.shared) {
      uc_ctl_remove_cache(dsp.uc, uint64_t(p.first), uint64_t(p.first) + Page);
      if (uc_mem_unmap(dsp.uc, p.first, Page) != UC_ERR_OK) {
        std::fprintf(stderr, "[adsp] failed to invalidate page %08X\n", p.first);
        dsp.faulted = true;
        return;
      }
    }
    dsp.shared.clear();
    dsp.invalidate = false;
  }
  // The scheduler grants at most one 250 us slice. Model 20 instructions
  // per microsecond and discard elapsed time while the clock was gated.
  size_t budget = 20 * std::min<uint64_t>(until_us - dsp.now, 250);
  dsp.now = until_us;
  uint32_t pc = 0, cpsr = 0;
  uc_reg_read(dsp.uc, UC_ARM_REG_PC, &pc);
  uc_reg_read(dsp.uc, UC_ARM_REG_CPSR, &cpsr);
  take_irq(pc, cpsr);
  uc_err err = uc_emu_start(dsp.uc, pc | ((cpsr >> 5) & 1), ~0ULL, 0, budget);
  if (err != UC_ERR_OK) {
    uc_reg_read(dsp.uc, UC_ARM_REG_PC, &pc);
    std::printf("[adsp] stopped at PC=0x%08X: %s\n", pc, uc_strerror(err));
    dsp.faulted = true;
  }
}
