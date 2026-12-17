#include "gpu.h"
#include "gpu_channel.h"
#include "gpu_memory.h"
#include "gic.h"
#include "regcache.h"
#include "../emu_state.h"

#include <cstdio>
#include <memory>

namespace {
constexpr unsigned Channels = 128, ChannelInst = 0x800000;
constexpr unsigned Bar1 = 0x1000000, UserStride = 0x200;
constexpr unsigned GpGet = 0x88, GpPut = 0x8c;
constexpr unsigned FifoBar1 = 0x2254, FifoIntr = 0x2100, FifoEnable = 0x2140;
constexpr uint32_t Bound = 1u << 31, BarValid = 1u << 28, MmuFault = 1u << 28;

struct Channel {
  uint32_t instance = 0, get = 0, put = 0;
  std::unique_ptr<GpuChannel> commands;
};
Channel channels[Channels];
RegCache regs;

// BAR1 is a window onto USERD. Moving the window does not change a
// channel's GET or the command state carried between submissions.
Channel *user_page(uint32_t offset, unsigned &word) {
  uint32_t bar = regs.get(FifoBar1);
  if (!(bar & BarValid))
    return nullptr;
  uint64_t base = Bar1 + (uint64_t(bar & 0x0fffffff) << 12);
  if (offset < base || offset - base >= Channels * UserStride)
    return nullptr;
  word = offset % UserStride;
  return &channels[(offset - base) / UserStride];
}

void interrupt() {
  gic_set_spi(157, (regs.get(FifoIntr) & regs.get(FifoEnable) & MmuFault) != 0);
}

bool kick(EmuState *s, Channel &ch, void (*increment)(unsigned)) {
  if (!(ch.instance & Bound))
    return false;
  // RAMFC and the page directory pointer are physical. Commands, the
  // GPFIFO itself, and the copy engine's surfaces are GPU virtual.
  uint64_t instance = uint64_t(ch.instance & 0x0fffffff) << 12;
  uint32_t ramfc[2], pd[2];
  if (!s->dma.read(DmaClient::Gpu, instance + 0x48, ramfc, sizeof(ramfc)) ||
      !s->dma.read(DmaClient::Gpu, instance + 0x200, pd, sizeof(pd)))
    return false;
  unsigned order = (ramfc[1] >> 16) & 31;
  if (!order || order > 16)
    return false;
  unsigned entries = 1u << order;
  if (ch.get >= entries || ch.put >= entries)
    return false;
  uint64_t ring = (uint64_t(ramfc[1] & 255) << 32) | (ramfc[0] & ~7u);
  uint64_t pdb = (uint64_t(pd[1] & 255) << 32) | (pd[0] & ~4095u);
  GpuMemory mem(s->dma, pdb, (pd[0] & 0x800) != 0);
  if (!ch.commands)
    ch.commands = std::make_unique<GpuChannel>();
  return ch.commands->submit(mem, ring, entries, ch.get, ch.put, increment);
}

uint32_t read_word(EmuState *state, unsigned reg) {
  if (!reg)
    return state->is_mariko ? 0x12e000a1 : 0x12b000a1;
  if (reg >= ChannelInst && reg < ChannelInst + 8 * Channels && !(reg & 7))
    return channels[(reg - ChannelInst) / 8].instance;
  unsigned word;
  if (Channel *ch = user_page(reg, word)) {
    if (word == GpGet) return ch->get;
    if (word == GpPut) return ch->put;
  }
  return regs.get(reg);
}
} // namespace

void gpu_reset() {
  for (auto &ch : channels)
    ch = Channel{};
  regs.clear();
  interrupt();
}

uint32_t gpu_read(EmuState *state, uint32_t offset, unsigned size) {
  unsigned shift = 8 * (offset & 3);
  if (!size || size > 4 || shift + size * 8 > 32)
    return 0;
  return (read_word(state, offset & ~3u) >> shift) & (0xffffffffu >> (32 - size * 8));
}

void gpu_write(EmuState *state, uint32_t offset, unsigned size, uint32_t value,
               void (*increment)(unsigned)) {
  unsigned reg = offset & ~3u, shift = 8 * (offset & 3);
  if (!reg || !size || size > 4 || shift + size * 8 > 32)
    return;
  uint32_t mask = (0xffffffffu >> (32 - size * 8)) << shift;
  uint32_t bits = (value << shift) & mask;
  uint32_t merged = (read_word(state, reg) & ~mask) | bits;
  if (reg == FifoIntr || reg == FifoEnable) {
    regs[reg] = reg == FifoIntr ? regs.get(reg) & ~bits : merged;
    interrupt();
    return;
  }
  if (reg >= ChannelInst && reg < ChannelInst + 8 * Channels && !(reg & 7)) {
    auto &ch = channels[(reg - ChannelInst) / 8];
    if (ch.instance != merged || !(merged & Bound)) {
      ch = Channel{};
      ch.instance = merged;
    }
    return;
  }
  unsigned word;
  if (Channel *ch = user_page(reg, word)) {
    if (word == GpGet)
      return;
    if (word == GpPut) {
      ch->put = merged;
      if (!kick(state, *ch, increment)) {
        if (!(regs.get(FifoIntr) & MmuFault))
          std::printf("[gpu] channel %u stopped at GET %u, PUT %u\n",
                      unsigned(ch - channels), ch->get, ch->put);
        regs[FifoIntr] |= MmuFault;
        interrupt();
      }
      return;
    }
  }
  // With synchronous execution there is no outstanding framebuffer flush.
  if (reg == 0x70000 || reg == 0x70004 || reg == 0x70010)
    merged &= ~3u;
  regs[reg] = merged;
}
