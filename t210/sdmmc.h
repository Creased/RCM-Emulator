#pragma once

#include <cstdint>
#include <unicorn/unicorn.h>

class BlockImage;

// Execute one SDMMC1/4 block command. Return SDHCI error interrupt bits.
uint32_t sdmmc_transfer(uc_engine *uc, BlockImage *image, uint32_t sector,
                        uint16_t count, bool read, uint16_t trnmod,
                        uint8_t hostctl, uint64_t adma_addr, uint32_t sysad);
