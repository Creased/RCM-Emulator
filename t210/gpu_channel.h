#pragma once

#include <cstdint>

class GpuMemory;

// One GM20B GPFIFO. A pushbuffer packet may span several ring entries.
class GpuChannel {
public:
  // GET always names the next uncommitted entry, including on failure.
  bool submit(GpuMemory &mem, uint64_t ring, uint32_t entries, uint32_t &get,
              uint32_t put, void (*increment)(unsigned));

private:
  struct Batch;
  bool decode(const uint32_t *words, uint32_t count, Batch &batch);
  bool method(unsigned subchannel, unsigned index, uint32_t value, Batch &batch);

  struct Packet {
    uint32_t op = 0, subchannel = 0, index = 0, left = 0;
  } packet;

  bool bound[8]{}; // subchannels bound to the channel's B0B5 copy engine
  uint32_t host_release[3]{}, dma_release[3]{};
  uint32_t copy[8]{}; // IN/OUT address pairs, pitches, line length and count
};
