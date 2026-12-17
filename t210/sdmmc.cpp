#include "sdmmc.h"
#include "block_image.h"

#include <vector>

namespace {
constexpr uint32_t data_timeout = 1u << 4;
constexpr uint32_t adma_error = 1u << 9;

// Visit each range once. Descriptor fetches always read memory, including
// when the actual command will write data into RAM.
template <typename Visit>
uint32_t ranges(const SdmmcDma &dma, size_t remaining, Visit visit) {
  if (!(dma.hostctl & 0x10))
    return visit(dma.address, remaining) ? 0 : data_timeout;

  const size_t stride = dma.hostctl & 0x08 ? 12 : 8;
  uint64_t table = dma.address;
  // Bound links and NOPs as well as data descriptors. A sector may span
  // several descriptors, and each descriptor can itself cross an IOVA page.
  for (int n = 0; n < 4096; ++n) {
    uint32_t desc[3] = {};
    if (!dma.bus.read(dma.client, table, desc, stride) || !(desc[0] & 1))
      return adma_error;
    uint64_t addr = desc[1] | (uint64_t(desc[2]) << 32);
    uint32_t act = (desc[0] >> 4) & 3;
    if (act == 3) {
      table = addr;
      continue;
    }
    if (act == 1) return adma_error;
    if (act == 2) {
      size_t length = desc[0] >> 16;
      if (!length) length = 65536;
      if (length > remaining) return adma_error;
      if (!visit(addr, length)) return data_timeout;
      remaining -= length;
    }
    if (desc[0] & 2) return remaining ? adma_error : 0;
    table += stride;
  }
  return adma_error;
}
} // namespace

uint32_t SdmmcDma::send(const uint8_t *src, size_t size) const {
  std::vector<DmaWrite> writes;
  auto error = ranges(*this, size, [&](uint64_t addr, size_t length) {
    writes.push_back({addr, src, length});
    src += length;
    return true;
  });
  if (error) return error;
  return bus.writev(client, writes.data(), writes.size()) ? 0 : data_timeout;
}

uint32_t SdmmcDma::transfer(BlockImage *image, uint32_t sector, uint16_t count,
                            bool read, uint16_t trnmod) const {
  uint64_t offset = uint64_t(sector) * BlockImage::sector_size;
  size_t size = count * BlockImage::sector_size;
  if (!image || read != bool(trnmod & 0x10) ||
      (!read && (offset > image->size() || size > image->size() - offset)))
    return data_timeout;

  // Stage a whole command so a fault on a later descriptor or page cannot
  // modify an earlier sector of the medium or part of the guest buffer.
  std::vector<uint8_t> buffer(size);
  if (read) {
    if (!image->read(offset, buffer.data(), size)) return data_timeout;
    return send(buffer.data(), size);
  }

  auto *dst = buffer.data();
  auto error = ranges(*this, size, [&](uint64_t addr, size_t length) {
    if (!bus.read(client, addr, dst, length)) return false;
    dst += length;
    return true;
  });
  if (error) return error;
  return image->write(offset, buffer.data(), size) ? 0 : data_timeout;
}
