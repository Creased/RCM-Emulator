#pragma once

#include "memory_map.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

// The emulation thread owns all RAM writers. A reader keeps the largest
// version across its pages. Every later store advances beyond that value,
// including writes to a less recently used page in the same range.
class WriteTracker {
  static constexpr size_t Shift = 12;
  static constexpr size_t IramPages = IRAM_SIZE >> Shift;
  static constexpr size_t Pages = IramPages + (DRAM_WINDOW_SIZE >> Shift);
  uintptr_t iram = 0, dram = 0;
  size_t iram_size = 0, dram_size = 0;
  std::vector<uint64_t> versions;
  uint64_t serial = 0, baseline = 0;
  uint64_t clean_frames = 0, dirty_frames = 0;

  size_t first_page(uint64_t a, size_t n, uint64_t ib, uint64_t db) const {
    if (a - db < dram_size && n <= dram_size - (a - db))
      return IramPages + ((a - db) >> Shift);
    if (a - ib < iram_size && n <= iram_size - (a - ib))
      return (a - ib) >> Shift;
    return Pages;
  }

  size_t page_count(uint64_t a, size_t n, uint64_t ib, uint64_t db) const {
    uint64_t base = a - db < dram_size ? db : ib;
    return 1 + (((a - base) % 4096 + n - 1) >> Shift);
  }

  void touch(uint64_t a, size_t n, uint64_t ib, uint64_t db) {
    if (!active() || !n)
      return;
    size_t i = first_page(a, n, ib, db);
    if (i != Pages) {
      size_t count = page_count(a, n, ib, db);
      std::fill_n(versions.begin() + i, count, ++serial);
    }
  }

public:
  void bind(uint8_t *ip, uint8_t *dp, size_t isize = IRAM_SIZE,
            size_t dsize = DRAM_WINDOW_SIZE) {
    iram = uintptr_t(ip);
    dram = uintptr_t(dp);
    iram_size = std::min(isize, size_t(IRAM_SIZE));
    dram_size = std::min(dsize, size_t(DRAM_WINDOW_SIZE));
    versions.resize(Pages);
    invalidate();
  }
  bool active() const { return !versions.empty(); }
  void disable() { versions.clear(); }
  void invalidate() { baseline = ++serial; }

  void physical(uint64_t addr, size_t n) {
    touch(addr, n, IRAM_BASE, DRAM_BASE);
  }
  void host(const uint8_t *ptr, size_t n) {
    touch(uintptr_t(ptr), n, iram, dram);
  }
  uint64_t generation(const uint8_t *ptr, size_t n) const {
    if (!active() || !n)
      return 0;
    size_t i = first_page(uintptr_t(ptr), n, iram, dram);
    if (i == Pages)
      return 0;
    size_t count = page_count(uintptr_t(ptr), n, iram, dram);
    auto start = versions.begin() + i;
    return std::max(baseline, *std::max_element(start, start + count));
  }
  void frame(bool clean) {
    if (active())
      ++(clean ? clean_frames : dirty_frames);
  }
  uint64_t clean_count() const { return clean_frames; }
  uint64_t dirty_count() const { return dirty_frames; }
};
