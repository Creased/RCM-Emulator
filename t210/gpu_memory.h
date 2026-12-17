#pragma once

#include "dma_bus.h"

// One GM20B channel's virtual address space. The directory base is a byte
// address in physical RAM. Every request sees the current guest tables.
class GpuMemory {
public:
  GpuMemory(DmaBus &bus, uint64_t pdb, bool big64k);
  bool read(uint64_t va, void *dst, size_t count);
  bool write(uint64_t va, const void *src, size_t count);
  // All addresses in the batch are GPU virtual. No stores on failure.
  bool writev(const DmaWrite *writes, size_t count);

private:
  DmaBus &bus;
  uint64_t directory;
  unsigned big_shift;

  bool lookup(uint64_t va, bool write, uint64_t &pa);
  bool resolve(uint64_t va, const void *src, size_t count,
               std::vector<DmaWrite> &physical);
};
