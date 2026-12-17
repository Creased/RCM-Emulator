#pragma once

#include "dma_bus.h"

class BlockImage;

// One SDMMC1/4 data phase. Both operations return SDHCI error interrupt bits.
struct SdmmcDma {
  DmaBus &bus;
  DmaClient client;
  uint8_t hostctl;
  uint64_t address;

  uint32_t send(const uint8_t *src, size_t size) const;
  uint32_t transfer(BlockImage *image, uint32_t sector, uint16_t count,
                    bool read, uint16_t trnmod) const;
};
