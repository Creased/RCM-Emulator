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
  static constexpr size_t HighFirst = IramPages + (DRAM_WINDOW_SIZE >> Shift);
  uintptr_t iram = 0, dram = 0, high = 0;
  size_t iram_size = 0, dram_size = 0, high_size = 0;
  std::vector<uint64_t> versions;
  uint64_t serial = 0, baseline = 0;
  uint64_t clean_frames = 0, dirty_frames = 0;

  struct Range { size_t first, count; };
  static Range pages(uint64_t offset, size_t n, uint64_t size, size_t first) {
    if (!n || offset >= size || n > size - offset)
      return {};
    return {first + size_t(offset >> Shift),
            1 + size_t(((offset & 4095) + n - 1) >> Shift)};
  }

  Range host_pages(uintptr_t a, size_t n) const {
    if (a - dram < dram_size)
      return pages(a - dram, n, dram_size, IramPages);
    if (a - iram < iram_size)
      return pages(a - iram, n, iram_size, 0);
    return pages(a - high, n, high_size, HighFirst);
  }

  void touch(Range r) {
    if (active() && r.count)
      std::fill_n(versions.begin() + r.first, r.count, ++serial);
  }

public:
  void bind(uint8_t *ip, uint8_t *dp, size_t isize = IRAM_SIZE,
            size_t dsize = DRAM_WINDOW_SIZE) {
    iram = uintptr_t(ip);
    dram = uintptr_t(dp);
    iram_size = std::min(isize, size_t(IRAM_SIZE));
    dram_size = std::min(dsize, size_t(DRAM_WINDOW_SIZE));
    high = high_size = 0;
    versions.resize(HighFirst);
    invalidate();
  }
  // Separate host allocation, contiguous physical page indices. Only a
  // tracker enabled by bind() needs storage for the optional bank.
  void bind_high(uint8_t *ptr, size_t size) {
    if (!active())
      return;
    high = uintptr_t(ptr);
    high_size = ptr ? std::min(size, size_t(DRAM_WINDOW_SIZE)) : 0;
    versions.resize(HighFirst + ((high_size + 4095) >> Shift));
    invalidate();
  }
  bool active() const { return !versions.empty(); }
  void disable() { versions.clear(); }
  void invalidate() { baseline = ++serial; }

  void physical(uint64_t addr, size_t n) {
    if (addr >= DRAM_HIGH_BASE)
      touch(pages(addr - DRAM_HIGH_BASE, n, high_size, HighFirst));
    else if (addr >= DRAM_BASE) {
      // A physical store can cross banks only when no gap separates them.
      uint64_t size = dram_size == DRAM_WINDOW_SIZE ? DRAM_WINDOW_SIZE + high_size : dram_size;
      touch(pages(addr - DRAM_BASE, n, size, IramPages));
    } else
      touch(pages(addr - IRAM_BASE, n, iram_size, 0));
  }
  void host(const uint8_t *ptr, size_t n) {
    touch(host_pages(uintptr_t(ptr), n));
  }
  uint64_t generation(const uint8_t *ptr, size_t n) const {
    if (!active() || !n)
      return 0;
    auto r = host_pages(uintptr_t(ptr), n);
    if (!r.count)
      return 0;
    auto start = versions.begin() + r.first;
    return std::max(baseline, *std::max_element(start, start + r.count));
  }
  void frame(bool clean) {
    if (active())
      ++(clean ? clean_frames : dirty_frames);
  }
  uint64_t clean_count() const { return clean_frames; }
  uint64_t dirty_count() const { return dirty_frames; }
};
