#pragma once

#include <cstdint>

struct EmuState;

// Audio processing engine. The host sees AMISC, AMC (including the ADSP
// exception vector page) and both interfaces of the audio GIC.
constexpr uint32_t AMISC_BASE = 0x702EC000;
constexpr uint32_t AMC_BASE   = 0x702EF000;
constexpr uint32_t AGICD_BASE = 0x702F9000;
constexpr uint32_t AGICC_BASE = 0x702FA000;

inline bool adsp_register(uint64_t a) {
  return a - AMISC_BASE < 0x2000 || a - AMC_BASE < 0x1000 ||
         a - AGICD_BASE < 0x2000;
}

void adsp_reset();
void adsp_set_lines(EmuState *state, bool clock, bool reset);
bool adsp_running();
void adsp_run(EmuState *state, uint64_t until_us);
void adsp_invalidate();
uint32_t adsp_read(EmuState *state, uint32_t address, unsigned size);
void adsp_write(EmuState *state, uint32_t address, unsigned size, uint32_t val);
