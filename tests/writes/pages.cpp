#include "t210/write_tracker.h"
#include "t210/dma_bus.h"

#include <cassert>
#include <cstdio>

int main() {
  // Host bases need not be page aligned.
  uint8_t iram[8193]{}, dram[12289]{};
  uint8_t *i = iram + 1, *d = dram + 1;
  WriteTracker w;
  assert(!w.active() && !w.generation(i, 1));
  // These small buffers represent independent allocations, with the
  // same per-page version indices used for the full emulator windows.
  w.bind(i, d, 8192, 12288);
  assert(!w.generation(d + 12287, 2));
  assert(!w.generation(i + 8192, 1));
  w.physical(IRAM_BASE + 4096, 1);
  assert(w.generation(i + 4096, 1) > w.generation(i, 1));
  auto initial = w.generation(d, 12288);
  assert(initial && !w.generation(d, 0));
  w.host(d + 4095, 2);
  assert(w.generation(d, 1) > initial);
  assert(w.generation(d, 1) == w.generation(d + 4096, 4096));
  assert(w.generation(d + 8192, 1) == initial);
  auto previous = w.generation(d, 8192);
  w.physical(DRAM_BASE + 4096, 1);
  assert(w.generation(d, 8192) > previous);
  assert(w.generation(d, 4096) == previous);

  DmaBus dma;
  dma.bind(i, 8192, d, 12288);
  dma.track_writes(&w);
  uint8_t bytes[2] = {1, 2};
  assert(!dma.writev(DmaClient::Afi, {{DRAM_BASE, bytes, 2},
                                     {DRAM_BASE + 12287, bytes, 2}}));
  assert(w.generation(d, 4096) == previous);
  assert(dma.write(DmaClient::Gpu, DRAM_BASE + 4095, bytes, 2));
  assert(w.generation(d, 4096) > previous);
  previous = w.generation(d, 12288);
  w.invalidate();
  assert(w.generation(d + 8192, 1) > previous);

  constexpr uint64_t High = 1ULL << 32;
  uint8_t upper[8194]{};
  auto *h = upper + 1;
  assert(!w.generation(h, 1));
  w.bind_high(h, 8193);
  previous = w.generation(h, 8193);
  assert(previous && !w.generation(h + 8192, 2));
  w.physical(High - 1, 2); // Truncated low bank leaves a gap.
  w.physical(High + 8192, 2);
  assert(w.generation(h, 8193) == previous);
  w.physical(High + 4095, 2);
  assert(w.generation(h, 1) > previous);
  assert(w.generation(h, 1) == w.generation(h + 4096, 1));
  assert(w.generation(h + 8192, 1) == previous);
  assert(w.generation(d, 12288) == previous);
  w.host(h + 8192, 1);
  assert(w.generation(h + 8192, 1) > w.generation(h, 8192));
  w.bind_high(nullptr, 0);
  assert(!w.generation(h, 1) && w.generation(d, 1));
  w.bind_high(h, 8193);
  w.bind(i, d, 8192, 12288);
  assert(!w.generation(h, 1));
  w.disable();
  w.bind_high(h, 8193);
  assert(!w.active() && !w.generation(d, 4096) && !w.generation(h, 1));
  std::puts("write tracking: PASS");
}
