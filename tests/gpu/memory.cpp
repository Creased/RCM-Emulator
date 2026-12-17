// Standalone GM20B page-walk checks using synthetic guest RAM.
#include "t210/gpu_memory.h"
#include "t210/memory_map.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

constexpr uint64_t Page = 4096, Limit = 1ULL << 38, Va = Limit / 2;
constexpr uint64_t Pdb = DRAM_BASE + Page, Small = DRAM_BASE + 0x10000;
constexpr uint64_t Large = DRAM_BASE + 0x60000, A = DRAM_BASE + 0x100000;
constexpr uint64_t B = DRAM_BASE + 0x200000, C = DRAM_BASE + 0x300000;
constexpr uint64_t Valid = 1, ReadOnly = 4, NoRead = 1ULL << 62;
constexpr std::array<uint8_t, 4> Bytes = {9, 7, 5, 3};

struct Fixture {
  std::vector<uint8_t> ram;
  DmaBus bus;
  GpuMemory gpu;
  unsigned shift;

  explicit Fixture(bool big64k)
      : ram(4 * 1024 * 1024), gpu(bus, Pdb, big64k), shift(big64k ? 16 : 17) {
    bus.bind(nullptr, 0, ram.data(), ram.size());
  }

  uint8_t *at(uint64_t pa) {
    CHECK(pa >= DRAM_BASE && pa - DRAM_BASE < ram.size());
    return ram.data() + (pa - DRAM_BASE);
  }

  void put(uint64_t pa, uint64_t value) {
    CHECK(pa + 7 < DRAM_BASE + ram.size());
    std::memcpy(at(pa), &value, 8);
  }

  void pde(uint64_t va, uint64_t small, uint64_t large = 0) {
    put(Pdb + 8 * (va >> (shift + 10)), (small << 32) | large);
  }
};

void large_pages(bool big64k) {
  Fixture f(big64k);
  auto &g = f.gpu;
  uint64_t size = 1ULL << f.shift;
  uint64_t edge = Va + 1024 * size;
  f.pde(Va, 8, (Large >> 8) | 2);  // coherent, volatile
  f.pde(edge, 0, (Large >> 8) | 1);
  f.put(Large + 1023 * 8, (A >> 8) | Valid);
  f.put(Large, (B >> 8) | Valid);
  CHECK(g.write(edge - 2, Bytes.data(), 4));
  CHECK(!std::memcmp(f.at(A + size - 2), Bytes.data(), 2));
  CHECK(!std::memcmp(f.at(B), Bytes.data() + 2, 2));
  std::array<uint8_t, 4> out{};
  CHECK(g.read(edge - 2, out.data(), 4) && out == Bytes);

  // The second 4 KiB in a big mapping has a small-page override. A
  // denied override cannot fall through to the writable big page.
  f.pde(Va, (Small >> 8) | 5, (Large >> 8) | 3);
  f.put(Small + 8, (C >> 8) | Valid | ReadOnly);
  CHECK(!g.write(Va + Page - 2, Bytes.data(), 4));
  CHECK(!*f.at(B + Page - 2) && !*f.at(B + Page) && !*f.at(C));
  f.put(Small + 8, (C >> 8) | Valid | NoRead);
  CHECK(g.write(Va + Page - 2, Bytes.data(), 4));
  CHECK(*f.at(B + Page - 2) == 9 && *f.at(C) == 5 && !*f.at(B + Page));
  out.fill(0);
  CHECK(!g.read(Va + Page - 2, out.data(), 4) && !out[0]);
  f.put(Small + 8, (C >> 8) | Valid);
  CHECK(g.read(Va + Page - 2, out.data(), 4) && out == Bytes);
  f.put(Large, ((B + Page) >> 8) | Valid);
  CHECK(!g.read(Va, out.data(), 1)); // misaligned big page
}

void atomic_batches() {
  Fixture f(false);
  auto &g = f.gpu;
  f.pde(Va, (Small >> 8) | 6);
  f.put(Small, (A >> 8) | Valid);
  DmaWrite rows[] = {{Va + 17, Bytes.data(), 4}, {Va + Page, Bytes.data(), 4}};
  for (uint64_t pte : {0ULL, (B >> 8) | 5ULL, (0x50000000ULL >> 8) | 1ULL,
                       ((B | (1ULL << 34)) >> 8) | 1ULL}) {
    f.put(Small + 8, pte);
    CHECK(!g.writev(rows, 2) && !*f.at(A + 17) && !*f.at(B));
  }
  f.put(Small + 8, (B >> 8) | Valid);
  CHECK(g.writev(rows, 2) && *f.at(A + 17) == 9 && *f.at(B) == 9);

  // A batched store can edit the PTE covering another output. The new
  // translation takes effect only on the next request.
  f.put(Small + 16, (Small >> 8) | Valid);
  uint64_t replacement = (C >> 8) | Valid;
  DmaWrite edit[] = {{Va + 2 * Page, &replacement, 8}, {Va, Bytes.data(), 4}};
  CHECK(g.writev(edit, 2) && *f.at(A) == 9 && !*f.at(C));
  CHECK(g.write(Va, Bytes.data(), 4) && *f.at(C) == 9);
}

void bounds_and_apertures() {
  Fixture f(true);
  auto &g = f.gpu;
  f.put(Small, (A >> 8) | Valid);
  *f.at(A) = 42;
  uint8_t byte = 0;
  for (unsigned aperture : {1, 2, 3, 5, 6, 7}) {
    f.pde(Va, (Small >> 8) | aperture);
    CHECK(g.read(Va, &byte, 1) && byte == 42);
  }
  CHECK(!g.read(Va + Limit, &byte, 1));
  CHECK(!g.write(Limit - 1, Bytes.data(), 4));
  CHECK(!g.read(Va, &byte, SIZE_MAX));
  CHECK(!g.read(Va, nullptr, 1) && !g.write(Va, nullptr, 1));
  CHECK(!g.writev(nullptr, 1) && g.writev(nullptr, 0));
  CHECK(g.read(Va, nullptr, 0) && g.write(Va, nullptr, 0));
  CHECK(!GpuMemory(f.bus, Pdb | (1ULL << 34), true).read(Va, &byte, 1));
  CHECK(!GpuMemory(f.bus, Pdb + 8, true).read(Va, &byte, 1));
  f.pde(Va, ((Small | (1ULL << 34)) >> 8) | 5);
  CHECK(!g.read(Va, &byte, 1));
  f.pde(Va, (Small >> 8) | 4); // VOL alone is not an aperture
  CHECK(!g.read(Va, &byte, 1));
  f.pde(Va, (Small >> 8) | 1);
  f.put(Small + 8, (0x50000000u >> 8) | Valid);
  *f.at(A + Page - 1) = 88;
  std::array<uint8_t, 2> out{};
  CHECK(!g.read(Va + Page - 1, out.data(), 2) && !out[0]);
}
} // namespace

int main() {
  large_pages(true);
  large_pages(false);
  atomic_batches();
  bounds_and_apertures();
  std::puts("gpu memory: PASS");
}
