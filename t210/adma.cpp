#include "adma.h"
#include "agic.h"
#include "audio_sink.h"
#include "dma_bus.h"

#include <algorithm>
#include <array>

namespace {
constexpr unsigned Channels = 22, Stride = 0x80;
constexpr unsigned IrqBase = 24;
constexpr uint32_t Command = 0x00, Reset = 0x04, Status = 0x0C,
                   IntStatus = 0x10, IntSet = 0x18, IntClear = 0x1C, Control = 0x24,
                   Config = 0x28, Residue = 0x30, Source = 0x34,
                   TransferCount = 0x44, PeriodCount = 0x54;
constexpr uint32_t GlobalCommand = 0xC00, GlobalReset = 0xC04,
                   GlobalStatus = 0xC10, GlobalIntStatus = 0xC14,
                   GlobalIntSet = 0xC1C, GlobalIntClear = 0xC20,
                   ChannelIntStatus = 0xC28, ChannelEnableStatus = 0xC2C;
constexpr uint32_t CountMask = 0x3FFFFFFC, Done = 1;
constexpr uint32_t ModeMask = 3u << 8, Continuous = 2u << 8,
                   DirectionMask = 15u << 12, MemoryToAhub = 4u << 12,
                   FlowControl = 1u << 1;

struct Channel {
  uint32_t control = 0x11004102, config = 0, source = 0, count = 0;
  uint32_t period_bytes = 0, remaining = 0, position = 0;
  uint16_t periods = 0;
  bool done = false;
  unsigned buffers() const { return ((config >> 28) & 7) + 1; }
  unsigned request() const { return control >> 28; }
  bool paused() const { return (control & 1) != 0; }
  bool playback() const {
    return (control & (ModeMask | DirectionMask | FlowControl)) ==
           (Continuous | MemoryToAhub | FlowControl);
  }
};
std::array<Channel, Channels> channel;
bool global_enabled = false;
bool transfer_error = false;
uint32_t running = 0;
uint64_t last_us = 0;
uint64_t fraction = 0; // fractional frames, with microseconds as the denominator
int sink = -1;
uint32_t sink_rate = 0;
constexpr size_t BatchFrames = 256;
std::array<int16_t, BatchFrames * 2> samples;
size_t buffered = 0;

void flush_samples() {
  if (buffered) {
    audio_stream_submit(samples.data(), buffered);
    buffered = 0;
  }
}

void stop_sink() {
  if (sink >= 0) {
    flush_samples();
    audio_stream_stop();
    sink = -1;
    sink_rate = 0;
  }
  fraction = 0;
}

void interrupt(unsigned id, bool pending) {
  auto &ch = channel[id];
  if (ch.done == pending)
    return;
  ch.done = pending;
  agic_set_spi(IrqBase + id, pending);
}

void stop_channel(unsigned id) {
  running &= ~(1u << id);
  if (sink == int(id))
    stop_sink();
}

int routed_channel(AdmaPlayback route) {
  if (!route.request || !route.rate)
    return -1;
  for (unsigned id = 0; id < Channels; ++id) {
    const auto &ch = channel[id];
    if ((running & (1u << id)) && ch.playback() && ch.request() == route.request)
      return int(id);
  }
  return -1;
}
} // namespace

bool adma_active() { return global_enabled && running; }

void adma_tick(DmaBus &bus, uint64_t now, AdmaPlayback route) {
  const uint64_t elapsed = now > last_us ? now - last_us : 0;
  last_us = std::max(last_us, now);
  int id = adma_active() ? routed_channel(route) : -1;
  if (id != sink || (id >= 0 && sink_rate != route.rate)) {
    stop_sink();
    if (id < 0)
      return;
    sink = id;
    sink_rate = route.rate;
    audio_stream_start(sink_rate);
    // Request line or clock just became live. Start at this boundary.
    return;
  }
  if (id < 0 || channel[id].paused())
    return;

  auto &ch = channel[id];
  const uint64_t ring_frames = uint64_t(ch.period_bytes / 4) * ch.buffers();
  // After a large jump the DMA can lap the CPU. Bound work to the current
  // buffer and at most one second of samples in a single scheduler call.
  uint64_t ticks = std::min<uint64_t>(elapsed, 1000000) * sink_rate + fraction;
  uint64_t frames = std::min(ticks / 1000000, ring_frames);
  fraction = ticks % 1000000;
  while (frames) {
    size_t n = std::min<uint64_t>({frames, BatchFrames - buffered, ch.remaining / 4});
    uint64_t addr = uint64_t(ch.source) + ch.position * uint64_t(ch.period_bytes) +
                    ch.period_bytes - ch.remaining;
    if (!bus.read(DmaClient::Ape, addr, samples.data() + buffered * 2, n * 4)) {
      // MC has captured the fault. No period completed and no data from
      // the failing transfer reached the sink.
      transfer_error = true;
      stop_channel(unsigned(id));
      return;
    }
    buffered += n;
    frames -= n;
    ch.remaining -= uint32_t(n * 4);
    if (buffered == BatchFrames)
      flush_samples();
    if (!ch.remaining) {
      ch.remaining = ch.period_bytes;
      ch.position = (ch.position + 1) % ch.buffers();
      ++ch.periods;
      interrupt(unsigned(id), true);
    }
  }
}

bool adma_read(uint32_t offset, uint32_t &value) {
  switch (offset) {
  case GlobalCommand: value = global_enabled; return true;
  case GlobalReset: case GlobalIntSet: case GlobalIntClear: value = 0; return true;
  case GlobalStatus: value = global_enabled ? 0xE | (running ? 1 : 0) : 0; return true;
  case GlobalIntStatus: value = transfer_error; return true;
  case ChannelEnableStatus: value = running; return true;
  case ChannelIntStatus:
    value = 0;
    for (unsigned id = 0; id < Channels; ++id)
      if (channel[id].done)
        value |= 1u << id;
    return true;
  }
  unsigned id = offset / Stride;
  if (id >= Channels)
    return false;
  const auto &ch = channel[id];
  bool enabled = (running & (1u << id)) != 0;
  switch (offset % Stride) {
  case Command: value = enabled; break;
  case Reset: case IntSet: case IntClear: value = 0; break;
  case Status:
    value = (ch.position << 20) | (enabled ? 1 | (ch.paused() ? 2 : 0) : 0);
    break;
  case IntStatus: value = ch.done ? Done : 0; break;
  case Control: value = ch.control; break;
  case Config: value = ch.config; break;
  case Source: value = ch.source; break;
  case TransferCount: value = ch.count; break;
  case Residue: value = ch.remaining; break;
  case PeriodCount: value = ch.periods; break;
  default: return false;
  }
  return true;
}

bool adma_write(uint32_t offset, uint32_t value, uint64_t now) {
  switch (offset) {
  case GlobalCommand:
    global_enabled = (value & 1) != 0;
    if (!global_enabled)
      stop_sink();
    last_us = std::max(last_us, now);
    return true;
  case GlobalReset:
    if (value & 1)
      adma_reset();
    return true;
  case GlobalIntSet: case GlobalIntClear:
    if (value & 1)
      transfer_error = offset == GlobalIntSet;
    return true;
  case GlobalStatus: case GlobalIntStatus:
  case ChannelIntStatus: case ChannelEnableStatus: return true;
  }
  unsigned id = offset / Stride;
  if (id >= Channels)
    return false;
  auto &ch = channel[id];
  switch (offset % Stride) {
  case Command:
    if (!(value & 1)) {
      stop_channel(id);
    } else if (!(running & (1u << id)) && ch.count) {
      ch.position = ch.periods = 0;
      ch.period_bytes = ch.remaining = ch.count;
      running |= 1u << id;
      last_us = std::max(last_us, now);
    }
    break;
  case Reset:
    if (value & 1) {
      stop_channel(id);
      interrupt(id, false);
      ch = {};
    }
    break;
  case IntClear:
    if (value & Done)
      interrupt(id, false);
    break;
  case IntSet:
    if (value & Done)
      interrupt(id, true);
    break;
  case Control: ch.control = value; break;
  case Config: ch.config = value; break;
  case Source: ch.source = value & ~3u; break;
  case TransferCount: ch.count = value & CountMask; break;
  case Status: case IntStatus: case Residue: case PeriodCount: break;
  default: return false;
  }
  return true;
}

void adma_reset() {
  stop_sink();
  for (unsigned id = 0; id < Channels; ++id)
    interrupt(id, false);
  channel = {};
  global_enabled = false;
  transfer_error = false;
  running = 0;
  last_us = 0;
}
