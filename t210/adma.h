#pragma once

#include <cstdint>

class DmaBus;

// ADMAIF request connected to the board codec and its current I2S clock.
struct AdmaPlayback {
  unsigned request = 0;
  uint32_t rate = 0;
};

bool adma_active();
void adma_tick(DmaBus &bus, uint64_t now, AdmaPlayback playback);
bool adma_read(uint32_t offset, uint32_t &value);
bool adma_write(uint32_t offset, uint32_t value, uint64_t now);
void adma_reset();
