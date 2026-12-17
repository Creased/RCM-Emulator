#include "gpu_memory.h"

#include <algorithm>

namespace {
constexpr uint64_t VaLimit = 1ULL << 38;
// GPU PA bit 34 selects the separate SMMU path, currently unsupported.
constexpr uint64_t PaLimit = 1ULL << 34;
constexpr unsigned PageSize = 4096;

uint64_t page_address(uint32_t descriptor) {
  return uint64_t(descriptor & ~15u) << 8;
}
} // namespace

GpuMemory::GpuMemory(DmaBus &bus, uint64_t pdb, bool big64k)
    : bus(bus), directory(pdb), big_shift(big64k ? 16 : 17) {}

bool GpuMemory::lookup(uint64_t va, bool write, uint64_t &pa) {
  // A directory entry covers 1024 big pages. Its upper word describes
  // the small-page table, and the lower word describes the big-page table.
  unsigned dir_shift = big_shift + 10;
  uint64_t slot = directory + 8 * (va >> dir_shift);
  uint32_t pde[2];
  if (slot >= PaLimit || !bus.read(DmaClient::Gpu, slot, pde, sizeof(pde)))
    return false;
  uint64_t offset = va & ((1ULL << dir_shift) - 1);
  for (unsigned shift : {12u, big_shift}) {
    uint32_t table = pde[shift == 12 ? 1 : 0];
    // Apertures 1..3 all use shared RAM. VOL is a cache attribute.
    if (!(table & 3))
      continue;
    uint64_t leaf = page_address(table) + 8 * (offset >> shift);
    uint32_t pte[2];
    if (leaf >= PaLimit || !bus.read(DmaClient::Gpu, leaf, pte, sizeof(pte)))
      return false;
    if (!(pte[0] & 1))
      continue;
    // A valid small leaf wins, including when it denies the access.
    uint64_t base = page_address(pte[0]);
    uint64_t mask = (1ULL << shift) - 1;
    if (base >= PaLimit || (base & mask) ||
        (write ? (pte[0] & 4) : (pte[1] & (1u << 30))))
      return false;
    pa = base + (va & mask);
    return true;
  }
  return false;
}

bool GpuMemory::resolve(uint64_t va, const void *src, size_t count,
                        std::vector<DmaWrite> &physical) {
  if (!count)
    return true;
  if (va >= VaLimit || count > VaLimit - va ||
      directory >= PaLimit || (directory & (PageSize - 1)))
    return false;
  const auto *in = static_cast<const uint8_t *>(src);
  const size_t first = physical.size();
  while (count) {
    uint64_t pa;
    if (!lookup(va, src != nullptr, pa))
      return false;
    // Even within a big mapping the next 4 KiB can have its own small
    // leaf. Coalesce only after checking its address and permissions.
    size_t n = std::min(count, size_t(PageSize - (va & (PageSize - 1))));
    if (physical.size() != first && physical.back().address + physical.back().count == pa)
      physical.back().count += n;
    else
      physical.push_back({pa, in, n});
    if (in)
      in += n;
    va += n;
    count -= n;
  }
  return true;
}

bool GpuMemory::read(uint64_t va, void *dst, size_t count) {
  std::vector<DmaWrite> spans;
  if ((!dst && count) || !resolve(va, nullptr, count, spans))
    return false;
  // The GPU bus route is physical. Check all backing before copying even
  // the first byte so a late physical hole leaves the destination intact.
  for (const auto &s : spans)
    if (!bus.check(DmaClient::Gpu, s.address, s.count, false))
      return false;
  auto *out = static_cast<uint8_t *>(dst);
  for (const auto &s : spans) {
    if (!bus.read(DmaClient::Gpu, s.address, out, s.count))
      return false;
    out += s.count;
  }
  return true;
}

bool GpuMemory::write(uint64_t va, const void *src, size_t count) {
  DmaWrite single{va, src, count};
  return writev(&single, 1);
}

bool GpuMemory::writev(const DmaWrite *writes, size_t count) {
  if (!writes && count)
    return false;
  std::vector<DmaWrite> spans;
  for (size_t i = 0; i < count; ++i) {
    const auto &w = writes[i];
    if ((!w.src && w.count) || !resolve(w.address, w.src, w.count, spans))
      return false;
  }
  return bus.writev(DmaClient::Gpu, spans.data(), spans.size());
}
