#include "t210/adma.h"
#include "t210/agic.h"
#include "t210/audio_sink.h"
#include "t210/dma_bus.h"
#include "t210/memory_map.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

constexpr unsigned Channel = 10, Spi = 24 + Channel;
constexpr uint32_t ChannelBase = Channel * 0x80, ChannelBit = 1u << Channel;
constexpr uint32_t Command = 0, Status = 0x0C, IrqStatus = 0x10, IrqClear = 0x1C,
                   Control = 0x24, Config = 0x28, Residue = 0x30, Source = 0x34,
                   TransferCount = 0x44, PeriodCount = 0x54;
constexpr uint32_t GlobalCommand = 0xC00, GlobalReset = 0xC04, GlobalStatus = 0xC10,
                   GlobalIrqStatus = 0xC14, GlobalIrqSet = 0xC1C, GlobalIrqClear = 0xC20,
                   ChannelIrqStatus = 0xC28, ChannelEnableStatus = 0xC2C;
constexpr uint32_t Enable = 1, Pause = 1, Done = 1, Paused = 2;
constexpr uint32_t Playback = (1u << 28) | (4u << 12) | (2u << 8) | (1u << 1);
constexpr AdmaPlayback Route{1, 48000};
constexpr unsigned PeriodFrames = 48, PeriodBytes = PeriodFrames * 4;

constexpr uint32_t Page = 4096, Iova = 0x61000000, Ring = Iova + Page - 64;
constexpr uint64_t Directory = DRAM_BASE + Page, Table = DRAM_BASE + 2 * Page;
constexpr uint64_t FirstPage = DRAM_BASE + 5 * Page, SecondPage = DRAM_BASE + 9 * Page;
constexpr uint64_t FirstEntry = Table + 4 * ((Iova >> 12) & 1023);
constexpr uint32_t EnableAsid = 1u << 31, NextLevel = 1u << 28;
constexpr uint32_t Read = 1u << 31, Write = 1u << 30, Nonsecure = 1u << 29;
constexpr uint32_t ReadWrite = Read | Write | Nonsecure;
constexpr unsigned ApeRead = 122;

bool spi_asserted = false;
unsigned streams_started = 0, streams_stopped = 0;
std::vector<int16_t> captured;

uint32_t reg(uint32_t offset) {
  uint32_t value = 0;
  CHECK(adma_read(offset, value));
  return value;
}

uint32_t ch(uint32_t offset) { return reg(ChannelBase + offset); }

struct Fixture {
  std::array<uint8_t, 10 * Page> dram{};
  DmaBus bus;
  uint64_t now = 2000;

  Fixture() {
    bus.bind(nullptr, 0, dram.data(), dram.size());
    bus.reset();
    mc_set(0x1C, 7); // MC_SMMU_PTB_ASID
    mc_set(0x20, entry(Directory, ReadWrite));
    put(Directory + 4 * (Iova >> 22), entry(Table, ReadWrite | NextLevel));
    put(FirstEntry, entry(FirstPage, ReadWrite));
    put(FirstEntry + 4, entry(SecondPage, ReadWrite));
    mc_set(0xAB8, EnableAsid | 7); // MC_SMMU_APE_ASID
    mc_set(0x234, 1u << (ApeRead - 96));
    mc_set(0x10, 1); // MC_SMMU_CONFIG
    CHECK(bus.translated(DmaClient::Ape));
  }

  static uint32_t entry(uint64_t physical, uint32_t attributes) {
    return uint32_t(physical >> 12) | attributes;
  }

  void put(uint64_t physical, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i)
      dram[physical - DRAM_BASE + i] = uint8_t(value >> (8 * i));
  }

  uint32_t mc_reg(uint32_t offset) {
    uint32_t value = 0;
    CHECK(bus.mc_read(offset, value));
    return value;
  }

  void mc_set(uint32_t offset, uint32_t value) { CHECK(bus.mc_write(offset, value)); }
  void set(uint32_t offset, uint32_t value) { CHECK(adma_write(offset, value, now)); }
  void set_ch(uint32_t offset, uint32_t value) { set(ChannelBase + offset, value); }

  void advance(uint64_t us) {
    now += us;
    adma_tick(bus, now, Route);
  }
};

void check_interrupt(bool asserted) {
  CHECK(spi_asserted == asserted);
  CHECK(ch(IrqStatus) == (asserted ? Done : 0));
  CHECK(reg(ChannelIrqStatus) == (asserted ? ChannelBit : 0));
}

void cyclic_playback() {
  Fixture f;
  std::vector<int16_t> ring;
  for (unsigned i = 0; i < 2 * PeriodFrames; ++i) {
    int16_t left = 1000 + i, right = -2000 - int(i);
    uint32_t iova = Ring + i * 4;
    uint64_t page = iova < Iova + Page ? FirstPage : SecondPage;
    f.put(page + (iova & (Page - 1)), uint16_t(left) | (uint32_t(uint16_t(right)) << 16));
    ring.push_back(left);
    ring.push_back(right);
  }

  adma_reset();
  CHECK(reg(GlobalStatus) == 0);
  f.set(GlobalCommand, Enable);
  uint32_t idle_status = reg(GlobalStatus);
  CHECK(idle_status && !(idle_status & Enable));
  f.set_ch(Source, Ring);
  f.set_ch(TransferCount, PeriodBytes);
  f.set_ch(Config, 1u << 28); // Two source periods.
  f.set_ch(Control, Playback);
  f.set_ch(Command, Enable);
  f.advance(0);
  CHECK(streams_started == 1 && streams_stopped == 0);
  CHECK(adma_active());
  CHECK(reg(GlobalStatus) == (idle_status | Enable));
  CHECK(reg(ChannelEnableStatus) == ChannelBit);

  // The first half-period crosses the SMMU page boundary in one DMA read.
  f.advance(500);
  CHECK(ch(Residue) == PeriodBytes / 2 && ch(PeriodCount) == 0);
  check_interrupt(false);
  f.set_ch(Control, Playback | Pause);
  f.advance(2000);
  CHECK(ch(Status) == (Enable | Paused));
  CHECK(ch(Residue) == PeriodBytes / 2 && ch(PeriodCount) == 0);
  check_interrupt(false);
  f.set_ch(Control, Playback);

  for (unsigned period = 1; period <= 3; ++period) {
    f.advance(period == 1 ? 500 : 1000);
    CHECK(ch(PeriodCount) == period && ch(Residue) == PeriodBytes);
    CHECK(ch(Status) == (Enable | ((period % 2) << 20)));
    CHECK(reg(GlobalIrqStatus) == 0);
    check_interrupt(true);
    f.set_ch(IrqClear, 0);
    check_interrupt(true);
    f.set_ch(IrqClear, Done);
    check_interrupt(false);
  }

  // Revoke read permission on the page used by the fourth period.
  f.put(FirstEntry + 4, Fixture::entry(SecondPage, Write | Nonsecure));
  f.mc_set(0x34, 0); // Flush the page table cache and then the TLB.
  f.mc_set(0x30, 0);
  f.advance(1000);
  CHECK(ch(PeriodCount) == 3 && ch(Residue) == PeriodBytes);
  CHECK(!adma_active() && ch(Command) == 0 && reg(ChannelEnableStatus) == 0);
  CHECK(reg(GlobalStatus) == idle_status);
  check_interrupt(false);
  CHECK(f.mc_reg(0) == (1u << 10));
  CHECK((f.mc_reg(8) & 0xFF) == ApeRead);
  CHECK(f.mc_reg(0x0C) == Ring + PeriodBytes);

  CHECK(streams_started == 1 && streams_stopped == 1);
  std::vector<int16_t> expected = ring;
  expected.insert(expected.end(), ring.begin(), ring.begin() + 2 * PeriodFrames);
  CHECK(captured == expected);

  CHECK(reg(GlobalIrqStatus) == 1);
  f.set(GlobalIrqClear, 0);
  CHECK(reg(GlobalIrqStatus) == 1);
  f.set(GlobalIrqClear, 1);
  CHECK(reg(GlobalIrqStatus) == 0);
  f.set(GlobalIrqSet, 1);
  CHECK(reg(GlobalIrqStatus) == 1);
  check_interrupt(false);
  f.set(GlobalReset, 1);
  CHECK(reg(GlobalReset) == 0 && reg(GlobalIrqStatus) == 0 && reg(GlobalStatus) == 0);
}
} // namespace

void agic_set_spi(unsigned spi, bool asserted) {
  CHECK(spi == Spi && spi_asserted != asserted);
  spi_asserted = asserted;
}

void audio_stream_start(uint32_t rate) {
  CHECK(rate == Route.rate);
  ++streams_started;
}

void audio_stream_submit(const int16_t *samples, size_t frames) {
  captured.insert(captured.end(), samples, samples + 2 * frames);
}

void audio_stream_stop() { ++streams_stopped; }

int main() {
  cyclic_playback();
  std::puts("audio DMA: PASS");
}
