#include "sdmmc.h"
#include "block_image.h"

#include <vector>

uint32_t sdmmc_transfer(uc_engine *uc, BlockImage *image, uint32_t sector,
                        uint16_t count, bool read, uint16_t trnmod,
                        uint8_t hostctl, uint64_t adma_addr, uint32_t sysad) {
  constexpr uint32_t data_timeout = 1u << 4;
  constexpr uint32_t adma_error = 1u << 9;
  uint64_t offset = uint64_t(sector) * BlockImage::sector_size;
  size_t remaining = count * BlockImage::sector_size;
  // Validate the entire write before processing even the first descriptor.
  if (!image || read != bool(trnmod & 0x10) ||
      (!read && (offset > image->size() || remaining > image->size() - offset)))
    return data_timeout;

  std::vector<uint8_t> buffer;
  auto transfer = [&](uint64_t addr, size_t length) {
    buffer.resize(length);
    if (read)
      return image->read(offset, buffer.data(), length) &&
             uc_mem_write(uc, addr, buffer.data(), length) == UC_ERR_OK;
    return uc_mem_read(uc, addr, buffer.data(), length) == UC_ERR_OK &&
           image->write(offset, buffer.data(), length);
  };

  bool dma = trnmod & 1;
  if (!dma || !(hostctl & 0x10)) {
    // Tegra SDMA uses 0x58 directly. Keep the existing SYSAD fallback
    // for payloads using the non-DMA path.
    return transfer(dma ? adma_addr : sysad, remaining) ? 0 : data_timeout;
  }

  // ADMA2 descriptors are 8 or 12 bytes. Bound the walk, including links
  // and NOPs, and advance in bytes because a sector may span descriptors.
  bool d64 = hostctl & 0x08;
  uint64_t table = adma_addr;
  for (int n = 0; n < 4096; ++n) {
    uint32_t desc[3] = {};
    if (uc_mem_read(uc, table, desc, d64 ? 12 : 8) != UC_ERR_OK ||
        !(desc[0] & 1))
      return adma_error;
    uint64_t addr = desc[1] | (uint64_t(desc[2]) << 32);
    uint32_t act = (desc[0] >> 4) & 3;
    if (act == 3) {
      table = addr;
      continue;
    }
    if (act == 2) {
      size_t length = desc[0] >> 16;
      if (!length) length = 65536;
      if (length > remaining) return adma_error;
      if (!transfer(addr, length)) return data_timeout;
      offset += length;
      remaining -= length;
    }
    if (desc[0] & 2) return remaining ? adma_error : 0;
    table += d64 ? 12 : 8;
  }
  return adma_error;
}
