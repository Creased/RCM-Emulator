// Standalone DMA tests with synthetic, physically addressed page tables.
#include "t210/dma_bus.h"
#include "t210/memory_map.h"
#include "t210/write_tracker.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

namespace {
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

constexpr uint32_t Status = 0, Mask = 4, Error = 8, ErrorAddress = 12, Config = 0x10;
constexpr uint32_t TlbConfig = 0x14, PtcConfig = 0x18;
constexpr uint32_t TlbFlush = 0x30, PtcFlush = 0x34, PtcHigh = 0x9B8;
constexpr uint32_t DcAsid = 0x240, DcbAsid = 0x244, VicAsid = 0x284;
constexpr uint32_t Asid = 0x1C, Ptb = 0x20, Translate = 0x228, XusbAsid = 0x28C;
constexpr uint32_t PageFault = 1u << 10, DecodeError = 1u << 6;
constexpr uint32_t Enable = 1u << 31, Table = 1u << 28;
constexpr uint32_t Read = 1u << 31, Write = 1u << 30, Nonsecure = 1u << 29;
constexpr uint32_t Full = Read | Write | Nonsecure;
constexpr uint64_t Page = 4096, Section = 4 * 1024 * 1024;
constexpr uint64_t Root = DRAM_BASE + Page, Leaf = DRAM_BASE + 2 * Page;
constexpr uint64_t Va = DRAM_BASE + 0x101000;
constexpr uint64_t A = DRAM_BASE + 0x501000, B = DRAM_BASE + 0x90A000;
constexpr DmaClient Xusb = DmaClient::Xusb;
constexpr std::array<uint8_t, 6> Data = {11, 22, 33, 44, 55, 66};

uint32_t entry(uint64_t physical, uint32_t attr = Full) {
  return uint32_t(physical >> 12) | attr;
}

uint64_t pde(uint64_t va, uint64_t root = Root) {
  return root + 4 * ((va >> 22) & 1023);
}

uint64_t pte(uint64_t va, uint64_t leaf = Leaf) {
  return leaf + 4 * ((va >> 12) & 1023);
}

struct Fixture {
  DmaBus dma;
  std::array<uint8_t, 8192> iram{};
  std::vector<uint8_t> dram;

  Fixture() : dram(4 * Section) {
    dma.bind(iram.data(), iram.size(), dram.data(), dram.size());
    dma.reset();
  }

  uint8_t *at(uint64_t address) {
    CHECK(address >= DRAM_BASE && address - DRAM_BASE < dram.size());
    return dram.data() + (address - DRAM_BASE);
  }

  void put(uint64_t address, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i)
      *at(address + i) = uint8_t(value >> (8 * i));
  }

  uint32_t reg(uint32_t off) {
    uint32_t value = 0;
    CHECK(dma.mc_read(off, value));
    return value;
  }

  void set(uint32_t off, uint32_t value) {
    CHECK(dma.mc_write(off, value));
  }

  void map(uint32_t root_attr = Full, uint32_t dir_attr = Full,
           uint32_t page_attr = Full) {
    set(Asid, 5);
    set(Ptb, entry(Root, root_attr));
    put(pde(Va), entry(Leaf, dir_attr | Table));
    put(pte(Va), entry(A, page_attr));
    set(XusbAsid, Enable | 5);
    set(Config, 1);
  }

  uint8_t get(DmaClient client, uint64_t address) {
    uint8_t byte = 0;
    CHECK(dma.read(client, address, &byte, 1));
    return byte;
  }

  void fault(uint64_t address, unsigned id, bool write, uint32_t flag = PageFault) {
    CHECK((reg(Status) & (PageFault | DecodeError)) == flag);
    uint32_t type = flag == PageFault ? 6 : 2;
    uint32_t high = uint32_t(address >> 32) << 20;
    CHECK((reg(Error) & 0x703100FFu) == ((type << 28) | high | (uint32_t(write) << 16) | id));
    CHECK(reg(ErrorAddress) == uint32_t(address));
  }
};

void physical_and_reset() {
  Fixture f;
  auto &d = f.dma;
  CHECK(!f.reg(Config) && !f.reg(Status));
  const auto last = IRAM_BASE + f.iram.size() - Data.size();
  CHECK(d.write(Xusb, last, Data.data(), Data.size()));
  CHECK(f.iram.back() == Data.back());
  CHECK(!d.write(Xusb, last + 1, Data.data(), Data.size()));
  CHECK(std::memcmp(&f.iram[f.iram.size() - Data.size()], Data.data(), Data.size()) == 0);
  CHECK(!d.check(Xusb, MC_BASE, 4, false));
  CHECK(!d.check(Xusb, DRAM_BASE + f.dram.size() - 1, 2, true));
  CHECK(!d.check(Xusb, UINT64_MAX - 1, 4, true));
  CHECK(!d.check(Xusb, Va, SIZE_MAX, false));
  CHECK(!d.check(Xusb, Va + (1ULL << 32), 1, true));

  f.map();
  *f.at(Va) = 17;
  *f.at(A) = 38;
  CHECK(f.get(Xusb, Va) == 38 && f.get(DmaClient::Usb2, Va) == 17);
  CHECK(!d.check(Xusb, Va + Page, 1, false));
  d.reset();
  CHECK(!f.reg(Config) && !f.reg(XusbAsid) && !f.reg(Status));
  f.set(Asid, 5);
  CHECK(!f.reg(Ptb));
  CHECK(f.get(Xusb, Va) == 17 && f.get(Xusb, last) == Data.front());
}

void pages() {
  Fixture f;
  auto &d = f.dma;
  f.map();
  constexpr auto start = Va + Page - 2;
  f.put(pte(Va + Page), entry(B));
  CHECK(d.write(Xusb, start, Data.data(), Data.size()));
  CHECK(!std::memcmp(f.at(A + Page - 2), Data.data(), 2));
  CHECK(!std::memcmp(f.at(B), Data.data() + 2, 4));
  CHECK(!*f.at(A + Page) && !*f.at(start) && !*f.at(Va + Page));
  auto result = Data;
  result.fill(0);
  CHECK(d.read(Xusb, start, result.data(), result.size()) && result == Data);
  f.put(pte(Va + Page), entry(A)); // Uncached walk sees the new mapping.
  CHECK(f.get(Xusb, Va + Page) == 0);
  CHECK(d.writev(Xusb, {{Va, Data.data(), 2}, {Va + Page + 2, Data.data() + 2, 4}}));
  CHECK(!std::memcmp(f.at(A), Data.data(), Data.size()));

  // The first write replaces the very PTE that maps the second write.
  // A batch uses its original translations. The next request sees the edit.
  f.put(pte(Va + Page), entry(Leaf));
  uint32_t updated = entry(B);
  CHECK(d.writev(Xusb, {{Va + Page + (pte(Va) - Leaf), &updated, 4},
                        {Va + 8, Data.data(), Data.size()}}));
  CHECK(!std::memcmp(f.at(A + 8), Data.data(), Data.size()));
  CHECK(f.get(Xusb, Va + 8) == 0);
}

void faults_are_atomic() {
  Fixture f;
  auto &d = f.dma;
  f.map();
  constexpr auto start = Va + Page - 2;
  f.put(pte(Va + Page), entry(B, Read | Nonsecure));
  CHECK(!d.write(Xusb, start, Data.data(), Data.size()));
  f.fault(Va + Page, 77, true);
  CHECK((f.reg(Error) & (Full >> 4)) == ((Read | Nonsecure) >> 4));
  CHECK(!*f.at(A + Page - 2) && !*f.at(B) && !*f.at(start) && !*f.at(Va + Page));
  CHECK(!d.writev(Xusb, {{Va, Data.data(), 2}, {Va + Page + 12, Data.data() + 2, 4}}));
  CHECK(!*f.at(A) && !*f.at(B + 12));
  auto result = Data;
  CHECK(!d.read(Xusb, Va + 2 * Page, result.data(), result.size()));
  f.set(Status, ~PageFault);
  f.fault(Va + Page, 77, true); // Later faults cannot replace the first.
  f.set(Status, PageFault);
  CHECK(!(f.reg(Status) & PageFault));
  f.put(pte(Va + Page), entry(Va + Page, 0)); // PFN present, no access.
  CHECK(!d.read(Xusb, start, result.data(), result.size()) && result == Data);
  f.fault(Va + Page, 76, false);
  f.set(Status, PageFault);
  f.put(pde(Va), 0);
  CHECK(!d.check(Xusb, Va + 17, 1, false));
  f.fault(Va + 17, 76, false);
  CHECK(!d.check(DmaClient::Usb2, MC_BASE, 4, false));
  CHECK(f.reg(Status) == (PageFault | DecodeError));
  CHECK(f.reg(ErrorAddress) == Va + 17);
  f.set(Status, PageFault);
  CHECK(!d.check(DmaClient::Usb2, MC_BASE + 4, 4, false));
  f.fault(MC_BASE + 4, 29, false, DecodeError);
}

void permissions() {
  Fixture f;
  for (int level = 0; level < 3; ++level) {
    for (uint32_t denied : {Read, Write, Nonsecure}) {
      uint32_t attr[] = {Full, Full, Full};
      attr[level] &= ~denied;
      f.map(attr[0], attr[1], attr[2]);
      CHECK(f.dma.check(Xusb, Va, 1, false) == (denied == Write));
      CHECK(f.dma.check(Xusb, Va, 1, true) == (denied == Read));
      f.fault(Va, denied == Write ? 77 : 76, denied == Write);
      CHECK((f.reg(Error) & (Full >> 4)) == ((Full & ~denied) >> 4));
      f.set(Status, PageFault);
    }
  }
  // The common reserved field [27:22] makes either table entry invalid.
  f.map();
  f.put(pde(Va), entry(Leaf, Full | Table | (1u << 22)));
  CHECK(!f.dma.check(Xusb, Va, 1, false));
  f.fault(Va, 76, false);
  f.set(Status, PageFault);
  f.map();
  f.put(pte(Va), entry(A, Full | (1u << 27)));
  CHECK(!f.dma.check(Xusb, Va, 1, true));
  f.fault(Va, 77, true);
}

void clients() {
  constexpr struct { DmaClient client; uint32_t asid, read_id, write_id; } routes[] = {
      {Xusb, XusbAsid, 76, 77}, {DmaClient::Afi, 0x238, 14, 49},
      {DmaClient::Sdmmc1, 0xA94, 96, 100}, {DmaClient::Sdmmc4, 0xAA0, 99, 103},
      {DmaClient::Vic, VicAsid, 108, 109}};
  Fixture f;
  f.map();
  for (auto route : routes) {
    const auto client = route.client;
    *f.at(Va) = 13;
    *f.at(A) = 27;
    f.set(route.asid, 5);
    CHECK(!f.dma.translated(client));
    CHECK(f.get(client, Va) == 13);
    f.set(route.asid, Enable | 5);
    f.set(Config, 0);
    CHECK(!f.dma.translated(client));
    CHECK(f.get(client, Va) == 13);
    f.set(Config, 1);
    CHECK(f.get(client, Va) == 27);
    for (bool write : {false, true}) {
      const auto id = write ? route.write_id : route.read_id;
      CHECK(f.dma.translated(client, write));
      CHECK(!f.dma.check(client, Va + Page, 1, write));
      f.fault(Va + Page, id, write);
      f.set(Status, PageFault);
      const auto off = Translate + 4 * (id / 32);
      const auto prior = f.reg(off);
      f.set(off, prior & ~(1u << (id % 32)));
      CHECK(!f.dma.translated(client, write) && f.dma.translated(client, !write));
      CHECK(f.dma.check(client, Va + Page, 1, write));
      CHECK(!f.dma.check(client, Va + Page, 1, !write));
      f.set(Status, PageFault);
      f.set(off, prior);
    }
  }
}

void scanout_clients() {
  Fixture f;
  f.map();
  f.set(DcAsid, Enable | 5);
  f.set(DcbAsid, Enable | 6);
  // Both controllers see the same IOVA, backed by different ASIDs.
  constexpr auto other = Root + 3 * Page;
  f.set(Asid, 6);
  f.set(Ptb, entry(other));
  f.put(pde(Va, other), entry(DRAM_BASE + 2 * Section));
  *f.at(A) = 11;
  *f.at(Va + 2 * Section) = 22;
  *f.at(Va) = 33;
  constexpr struct { DmaClient client; unsigned id, expected; } cases[] = {
      {DmaClient::DcA, 1, 11}, {DmaClient::DcB, 3, 11}, {DmaClient::DcC, 5, 11},
      {DmaClient::DcD, 115, 11}, {DmaClient::DcT, 90, 11}, {DmaClient::DcCursor, 16, 11},
      {DmaClient::DcbA, 2, 22}, {DmaClient::DcbB, 4, 22}, {DmaClient::DcbC, 6, 22},
      {DmaClient::DcbCursor, 17, 22}};
  for (auto c : cases) {
    CHECK(f.dma.translated(c.client) && f.get(c.client, Va) == c.expected);
    CHECK(!f.dma.translated(c.client, true) && !f.dma.check(c.client, Va, 1, true));
    CHECK(!f.dma.check(c.client, Va + Section, 1, false));
    f.fault(Va + Section, c.id, false);
    f.set(Status, PageFault);
    auto off = Translate + 4 * (c.id / 32);
    auto prior = f.reg(off);
    f.set(off, prior & ~(1u << (c.id % 32)));
    CHECK(!f.dma.translated(c.client) && f.get(c.client, Va) == 33);
    CHECK(f.dma.translated(c.id == 1 ? DmaClient::DcB : DmaClient::DcA));
    f.set(off, prior);
  }
}

void mapped_pages() {
  Fixture f;
  auto &d = f.dma;
  constexpr auto vic = DmaClient::Vic;
  std::vector<uint8_t *> pages;
  CHECK(d.map_pages(vic, IRAM_BASE + 17, Page, false, pages));
  CHECK(pages.size() == 2 && pages[0] == f.iram.data() && pages[1] == f.iram.data() + Page);
  CHECK(d.map_pages(vic, Va, 0, true, pages) && pages.empty());
  f.map(Full, Full, Nonsecure | Write);
  f.set(VicAsid, Enable | 5);
  f.put(pte(Va + Page), entry(B));
  CHECK(d.map_pages(vic, Va + Page - 2, 6, true, pages));
  CHECK(pages.size() == 2 && pages[0] == f.at(A) && pages[1] == f.at(B));
  pages[0][Page - 1] = 17;
  pages[1][0] = 38;
  CHECK(*f.at(A + Page - 1) == 17 && *f.at(B) == 38 && !*f.at(Va + Page));
  CHECK(!d.map_pages(vic, Va + 16, 1, false, pages) && pages.empty());
  f.fault(Va + 16, 108, false);
  f.set(Status, PageFault);
  CHECK(!d.map_pages(vic, Va + 16, 2 * Page, true, pages) && pages.empty());
  f.fault(Va + 2 * Page, 109, true);
  f.put(pde(Va), entry(DRAM_BASE + Section));
  CHECK(d.map_pages(vic, Va + 4, 3 * Page - 4, false, pages));
  CHECK(pages.size() == 3 && pages[0] == f.at(Va + Section) &&
        pages[2] == f.at(Va + Section + 2 * Page));
  CHECK(!d.map_pages(vic, UINT64_MAX - 1, 4, false, pages) && pages.empty());
}

void cache_flushes() {
  Fixture f;
  f.map();
  f.set(TlbConfig, 0x30000030);
  f.set(PtcConfig, 0x28000F3F);
  *f.at(A) = 1;
  *f.at(B) = 2;
  // Two pages in the same 64-byte PTC atom but different 16 KiB groups.
  constexpr auto next = Va + 4 * Page;
  constexpr uint32_t group = ((Va & 0xFFFFC000u) >> 12) | 3;
  constexpr uint32_t section = ((Va & 0xFFC00000u) >> 12) | 2;
  constexpr uint32_t asid5 = Enable | (5u << 24);
  f.put(pte(next), entry(A));
  CHECK(f.get(Xusb, Va) == 1);
  f.put(pte(Va), entry(B, Nonsecure | Read));
  f.put(pte(next), entry(B));
  CHECK(f.get(Xusb, next) == 1); // The earlier fill cached the complete atom.
  f.set(PtcHigh, 1);
  f.set(PtcFlush, pte(Va) | 1);
  f.set(TlbFlush, asid5 | group);
  CHECK(f.get(Xusb, Va) == 1); // Same low address, wrong physical high word.
  f.set(PtcHigh, 0);
  f.set(PtcFlush, (pte(Va) + 64) | 1);
  f.set(TlbFlush, 0);
  CHECK(f.get(Xusb, Va) == 1 && f.get(Xusb, next) == 1);
  f.set(PtcFlush, pte(next) | 1);
  f.set(TlbFlush, Enable | (6u << 24) | group);
  CHECK(f.get(Xusb, Va) == 1); // Right atom, wrong ASID.
  f.set(TlbFlush, asid5 | group);
  CHECK(f.get(Xusb, Va) == 2 && f.get(Xusb, next) == 1);
  CHECK(!f.dma.check(Xusb, Va, 1, true)); // A cached read never grants write.
  f.fault(Va, 77, true);
  f.set(Status, PageFault);
  f.set(TlbFlush, section);
  CHECK(f.get(Xusb, next) == 2);

  // Cache a section and page independently for the same low VA. ASID
  // invalidation spans clients and all high words selecting that ASID.
  constexpr auto high = Va + (1ULL << 32);
  constexpr auto other = Root + 3 * Page;
  f.set(Asid, 6);
  f.set(Ptb, entry(other));
  f.set(XusbAsid, Enable | (6u << 8) | 5);
  f.set(VicAsid, Enable | 5);
  f.put(pde(Va, other), entry(DRAM_BASE + 2 * Section));
  *f.at(Va + 2 * Section) = 3;
  CHECK(f.get(Xusb, high) == 3);
  f.put(pde(Va, other), entry(DRAM_BASE + Section));
  f.put(pte(Va), entry(A));
  f.set(PtcFlush, 0);
  f.set(TlbFlush, asid5);
  CHECK(f.get(DmaClient::Vic, Va) == 1 && f.get(Xusb, high) == 3);
  f.set(TlbFlush, 0);
  CHECK(f.get(Xusb, high) == 1);
  f.set(Ptb, entry(other, Write | Nonsecure));
  CHECK(!f.dma.check(Xusb, high, 1, false)); // PTB permissions changed.
  f.fault(high, 76, false);
  f.dma.reset();
  CHECK(!f.reg(PtcConfig) && !f.reg(TlbConfig) && !f.reg(PtcHigh));
}

void interrupts() {
  Fixture f;
  f.map();
  static bool asserted = true;
  f.dma.set_irq([](bool level) { asserted = level; });
  CHECK(!asserted);
  CHECK(!f.dma.check(Xusb, Va + Page, 1, false) && !asserted);
  f.set(Mask, DecodeError);
  CHECK(!asserted);
  f.set(Mask, PageFault);
  CHECK(asserted);
  f.set(Mask, 0);
  CHECK(!asserted && f.reg(Status) == PageFault);
  f.set(Mask, PageFault | DecodeError);
  CHECK(asserted && !f.dma.check(DmaClient::Usb2, MC_BASE, 4, false));
  f.set(Status, PageFault);
  CHECK(asserted && f.reg(Status) == DecodeError);
  f.set(Status, DecodeError);
  CHECK(!asserted);
  CHECK(!f.dma.check(Xusb, Va + Page, 1, true) && asserted);
  f.dma.reset();
  CHECK(!asserted && !f.reg(Mask));
}

void sections_and_asids() {
  Fixture f;
  constexpr uint64_t other = Root + 3 * Page, span = 1ULL << 32;
  constexpr uint64_t upper = DRAM_BASE + 3 * Section;
  constexpr uint64_t lower = DRAM_BASE + Section;
  f.map();
  f.set(Asid, 127);
  CHECK(!f.reg(Ptb));
  f.set(Ptb, entry(other));
  f.set(Asid, 6);
  f.set(Ptb, entry(other + Page));
  f.set(Asid, 7);
  f.set(Ptb, entry(other + 2 * Page));
  f.set(Asid, 5);
  CHECK(f.reg(Ptb) == entry(Root));
  f.set(XusbAsid, Enable | 0x07067F05u);
  f.put(pde(span - 1), entry(upper));
  f.put(pde(0, other), entry(lower));
  // Crossing 4 GiB changes both the directory index and the client ASID.
  CHECK(f.dma.write(Xusb, span - 2, Data.data(), Data.size()));
  CHECK(!std::memcmp(f.at(upper + Section - 2), Data.data(), 2));
  CHECK(!std::memcmp(f.at(lower), Data.data() + 2, 4));
  f.put(pde(0, other + Page), entry(upper));
  f.put(pde(0, other + 2 * Page), entry(lower + Section));
  *f.at(upper) = 77;
  *f.at(lower + Section) = 88;
  CHECK(f.get(Xusb, 2 * span) == 77 && f.get(Xusb, 3 * span) == 88);
  f.set(0x238, Enable | 127);
  CHECK(f.get(DmaClient::Afi, 0) == Data[2] && f.get(Xusb, 2 * span) == 77);
  CHECK(!f.dma.check(Xusb, 3 * span + Va, 1, false));
  f.fault(3 * span + Va, 76, false);
  f.set(Status, PageFault);
  CHECK(!f.dma.check(Xusb, 4 * span + Va, 1, true));
  f.put(pde(Va), entry(lower, Read | Nonsecure));
  CHECK(f.dma.check(Xusb, Va, Page + 1, false));
  CHECK(!f.dma.check(Xusb, Va, Page + 1, true));
}

void high_physical_addresses() {
  Fixture f;
  constexpr uint64_t high = 1ULL << 33;
  // Every address would have valid backing if its high bits were lost.
  f.map();
  f.set(Ptb, entry(high | Root));
  CHECK(!f.dma.check(Xusb, Va, 1, false));
  f.fault(Va, 76, false);
  f.set(Status, PageFault);
  f.set(Ptb, entry(Root));
  f.put(pde(Va), entry(high | Leaf, Full | Table));
  CHECK(!f.dma.check(Xusb, Va, 1, false));
  f.fault(Va, 76, false);
  f.set(Status, PageFault);

  // A valid translation to unbacked RAM instead records the physical byte.
  f.put(pde(Va), entry(Leaf, Full | Table));
  f.put(pte(Va), entry(high | A));
  CHECK(!f.dma.write(Xusb, Va + 37, Data.data(), Data.size()));
  f.fault((high | A) + 37, 77, true, DecodeError);
  CHECK(!*f.at(A + 37) && !*f.at(Va + 37));
  f.set(Status, DecodeError);
  CHECK(!f.reg(Status));
  f.put(pde(Va), entry(high | DRAM_BASE));
  CHECK(!f.dma.check(Xusb, Va, 1, false));
  f.fault(high | Va, 76, false, DecodeError);
}

void split_dram() {
  // No value initialization: only the last page of this allocation is touched.
  std::unique_ptr<uint8_t[]> low(new uint8_t[DRAM_WINDOW_SIZE]);
  auto *tail = low.get() + DRAM_WINDOW_SIZE - 2;
  tail[0] = tail[1] = 0;
  std::array<uint8_t, 3 * Page> high{};
  constexpr uint64_t Base = 1ULL << 32;
  Fixture f;
  auto &d = f.dma;
  d.bind(f.iram.data(), f.iram.size(), low.get(), DRAM_WINDOW_SIZE);
  CHECK(!d.write(Xusb, Base - 2, Data.data(), Data.size()));
  f.fault(Base, 77, true, DecodeError);
  CHECK(!tail[0] && !tail[1]);
  f.set(Status, DecodeError);
  d.bind_high(high.data(), high.size());
  d.reset(); // Reset clears translations but preserves bindings.

  WriteTracker writes;
  writes.bind(f.iram.data(), low.get(), f.iram.size());
  writes.bind_high(high.data(), high.size());
  d.track_writes(&writes);
  auto initial = writes.generation(tail, 2);
  CHECK(!writes.generation(tail, 3)); // No contiguous host range here.
  CHECK(!d.writev(Xusb, {{Base - 2, Data.data(), Data.size()},
                         {Base + high.size() - 1, Data.data(), 2}}));
  f.fault(Base + high.size(), 77, true, DecodeError);
  CHECK(!tail[0] && !high[0] && !high.back());
  CHECK(writes.generation(tail, 2) == initial && writes.generation(high.data(), 1) == initial);
  f.set(Status, DecodeError);
  CHECK(d.write(Xusb, Base - 2, Data.data(), Data.size()));
  CHECK(!std::memcmp(tail, Data.data(), 2));
  CHECK(!std::memcmp(high.data(), Data.data() + 2, Data.size() - 2));
  CHECK(writes.generation(tail, 2) > initial && writes.generation(high.data(), 1) > initial);
  writes.physical(Base - 1, 2);
  CHECK(writes.generation(tail, 2) == writes.generation(high.data(), 1));
  std::array<uint8_t, Data.size()> result{};
  CHECK(d.read(Xusb, Base - 2, result.data(), result.size()) && result == Data);
  std::vector<uint8_t *> pages;
  CHECK(d.map_pages(Xusb, Base - 2, result.size(), false, pages));
  CHECK(pages.size() == 2 && pages[0] == tail - (Page - 2) && pages[1] == high.data());

  // Both page table levels reside above 4 GiB. Adjacent IOVAs straddle
  // the physical bank boundary, with no change in the device ASID.
  constexpr auto root = Base + Page, leaf = Base + 2 * Page;
  auto put = [&](uint64_t addr, uint32_t word) {
    CHECK(d.write(DmaClient::Gpu, addr, &word, sizeof(word)));
  };
  put(pde(Va, root), entry(leaf, Full | Table));
  put(pte(Va, leaf), entry(Base - Page));
  put(pte(Va + Page, leaf), entry(Base));
  f.set(Asid, 5);
  f.set(Ptb, entry(root));
  f.set(XusbAsid, Enable | 5);
  f.set(TlbConfig, 0x30000030);
  f.set(PtcConfig, 0x28000F3F);
  f.set(Config, 1);
  constexpr auto start = Va + Page - 2;
  result.fill(0);
  CHECK(d.read(Xusb, start, result.data(), result.size()) && result == Data);
  result.fill(0x5a);
  CHECK(d.write(Xusb, start, result.data(), result.size()));
  CHECK(tail[1] == 0x5a && high[0] == 0x5a);
  d.bind_high(nullptr, 0);
  CHECK(!d.check(Xusb, start, 1, false)); // Neither cache may retain the tables.
  f.fault(start, 76, false);
  d.reset();
  result.fill(0);
  CHECK(!d.read(Xusb, Base - 2, result.data(), result.size()));
  CHECK(!result[0] && !result[1]);
  f.fault(Base, 76, false, DecodeError);
}
} // namespace

int main() {
  physical_and_reset();
  pages();
  faults_are_atomic();
  permissions();
  clients();
  scanout_clients();
  mapped_pages();
  cache_flushes();
  interrupts();
  sections_and_asids();
  high_physical_addresses();
  split_dram();
  std::puts("dma bus: PASS");
}
