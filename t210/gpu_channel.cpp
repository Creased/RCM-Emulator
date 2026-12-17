#include "gpu_channel.h"
#include "gpu_memory.h"

#include <cstdio>
#include <vector>

namespace {
// A single doorbell runs synchronously. Bound its work even when every
// descriptor in a large ring refers to the same long pushbuffer.
struct Budget {
  uint32_t words = 1u << 21;
  uint32_t bytes = 64u << 20;
  uint32_t rows = 65536;
  uint32_t signals = 65536;
};

uint64_t address(const uint32_t *pair) {
  return (uint64_t(pair[0]) << 32) | pair[1];
}

bool unsupported(const char *what, uint32_t value) {
  static unsigned warnings = 0;
  if (warnings++ < 8)
    std::fprintf(stderr, "[gpu] unsupported %s 0x%X\n", what, value);
  return false;
}
} // namespace

// Keep the bytes of a copy and any trailing semaphore releases alive until
// writev has checked every destination. No side effects on a failed entry.
struct GpuChannel::Batch {
  GpuMemory &mem;
  Budget &budget;
  std::vector<uint8_t> data;
  std::vector<DmaWrite> writes;
  struct Release {
    uint64_t va;
    uint32_t value;
  };
  std::vector<Release> releases;
  std::vector<unsigned> increments;

  Batch(GpuMemory &m, Budget &b) : mem(m), budget(b) {}

  bool release(const uint32_t *regs) {
    if (!budget.signals)
      return false;
    --budget.signals;
    releases.push_back({address(regs), regs[2]});
    return true;
  }

  bool transfer(const uint32_t *regs, bool pitched) {
    // A second copy could read the first one's pending writes, even through
    // aliases. Require a separate entry for each data launch.
    if (!writes.empty() || !releases.empty())
      return unsupported("copy after pending write, width", regs[6]);
    const uint32_t width = regs[6], height = pitched ? regs[7] : 1;
    if (!width || !height)
      return true;
    const uint32_t in_pitch = pitched ? regs[4] : width;
    const uint32_t out_pitch = pitched ? regs[5] : width;
    if (in_pitch < width || out_pitch < width ||
        in_pitch > INT32_MAX || out_pitch > INT32_MAX)
      return unsupported("pitch for line length", width);
    if (height > budget.rows || width > budget.bytes / height)
      return false;
    budget.rows -= height;
    budget.bytes -= width * height;

    data.resize(size_t(width) * height);
    writes.reserve(height);
    uint64_t src = address(regs), dst = address(regs + 2);
    for (uint32_t y = 0; y < height; ++y) {
      auto *row = data.data() + size_t(y) * width;
      if (!mem.read(src, row, width))
        return false;
      writes.push_back({dst, row, width});
      src += in_pitch;
      dst += out_pitch;
    }
    return true;
  }

  bool commit() {
    for (const auto &r : releases)
      writes.push_back({r.va, &r.value, sizeof(r.value)});
    return writes.empty() || mem.writev(writes.data(), writes.size());
  }
};

// Method indices in a Maxwell pushbuffer are word offsets.
bool GpuChannel::method(unsigned subchannel, unsigned index, uint32_t value,
                        Batch &batch) {
  switch (index) {
  case 0: // SET_OBJECT
    if ((value & 0xFFFF) != 0xB0B5)
      return unsupported("engine class", value);
    bound[subchannel] = true;
    return true;
  case 4: case 5: case 6:
    host_release[index - 4] = value;
    return true;
  case 7: // SEMAPHORE_D, release one word without a timestamp
    if (value != 0x01000002)
      return unsupported("host semaphore operation", value);
    return batch.release(host_release);
  case 0x1C: // SYNCPOINT_A, threshold ignored for increment
    return true;
  case 0x1D: {
    unsigned id = (value >> 8) & 0xFFF;
    if (!(value & 1) || id >= 192)
      return unsupported("syncpoint operation", value);
    if (!batch.budget.signals)
      return false;
    --batch.budget.signals;
    batch.increments.push_back(id);
    return true;
  }
  }

  if (!bound[subchannel])
    return unsupported("unbound subchannel", subchannel);
  if (index >= 0x90 && index <= 0x92) {
    dma_release[index - 0x90] = value;
    return true;
  }
  if (index >= 0x100 && index <= 0x107) {
    copy[index - 0x100] = value;
    return true;
  }
  if (index != 0xC0)
    return unsupported("copy method", index);

  // LAUNCH_DMA: linear bytes or pitch-to-pitch rows. Both transfer types
  // finish synchronously, including any requested flush. Reject block
  // layouts, remaps, interrupts and timestamped releases.
  constexpr uint32_t Transfer = 3, Flush = 4, Release = 8;
  constexpr uint32_t BothPitch = 3 << 7, MultiLine = 1 << 9;
  constexpr uint32_t Supported = Transfer | Flush | Release | BothPitch | MultiLine;
  if ((value & ~Supported) || (value & Transfer) == Transfer ||
      ((value & MultiLine) && (value & BothPitch) != BothPitch))
    return unsupported("LAUNCH_DMA", value);
  if ((value & Transfer) && !batch.transfer(copy, value & MultiLine))
    return false;
  return !(value & Release) || batch.release(dma_release);
}

bool GpuChannel::decode(const uint32_t *words, uint32_t count, Batch &batch) {
  constexpr unsigned Inc = 1, NonInc = 3, Immediate = 4, OneInc = 5, End = 7;
  for (uint32_t i = 0; i < count; ++i) {
    uint32_t word = words[i];
    if (!packet.left) {
      if (!word) // NOP
        continue;
      packet.op = word >> 29;
      if (packet.op == End)
        break;
      packet.subchannel = (word >> 13) & 7;
      packet.index = word & 0x1FFF;
      packet.left = (word >> 16) & 0x1FFF;
      if (packet.op == Inc || packet.op == NonInc || packet.op == OneInc)
        continue;
      if (packet.op != Immediate)
        return unsupported("pushbuffer header", word);
      word = packet.left;
      packet.left = 1;
    }
    if (!method(packet.subchannel, packet.index, word, batch))
      return false;
    --packet.left;
    if (packet.op == Inc || packet.op == OneInc)
      ++packet.index;
    if (packet.op == OneInc)
      packet.op = NonInc;
  }
  return true;
}

bool GpuChannel::submit(GpuMemory &mem, uint64_t ring, uint32_t entries,
                        uint32_t &get, uint32_t put,
                        void (*increment)(unsigned)) {
  if (entries < 2 || entries > 65536 || (entries & (entries - 1)) ||
      get >= entries || put >= entries || (ring & 7) || ring >= (1ULL << 38))
    return false;

  Budget budget;
  std::vector<uint32_t> words;
  while (get != put) {
    uint32_t desc[2];
    if (!mem.read(ring + uint64_t(get) * 8, desc, sizeof(desc)))
      return false;
    const uint32_t count = (desc[1] >> 10) & 0x1FFFFF;
    if (count > budget.words)
      return false;
    budget.words -= count;
    if (count) {
      uint64_t va = (uint64_t(desc[1] & 0xFF) << 32) | (desc[0] & ~3u);
      words.resize(count);
      if (!mem.read(va, words.data(), words.size() * sizeof(uint32_t)))
        return false;
      // Register writes and the packet cursor also roll back on a fault.
      GpuChannel next = *this;
      Batch batch(mem, budget);
      if (!next.decode(words.data(), count, batch) ||
          (!increment && !batch.increments.empty()) || !batch.commit())
        return false;
      *this = next;
      for (unsigned id : batch.increments)
        increment(id);
    }
    get = (get + 1) & (entries - 1);
  }
  return true;
}
