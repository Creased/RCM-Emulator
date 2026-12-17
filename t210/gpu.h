#pragma once

#include <cstdint>

struct EmuState;

// GM20B register space and the BAR1 user pages. A doorbell completes
// synchronously on the emulation thread, like the VIC compose trigger.
void gpu_reset();
uint32_t gpu_read(EmuState *state, uint32_t offset, unsigned size);
void gpu_write(EmuState *state, uint32_t offset, unsigned size, uint32_t value,
               void (*increment)(unsigned));
