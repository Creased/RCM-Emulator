#include "bcm4356_msgbuf.h"
#include "bcm4356.h"
#include "dma_bus.h"

#include <algorithm>
#include <cstring>
#include <utility>

namespace {
// Broadcom PCIe shared v5. Offsets here are relative to the TCM allocation.
// Pointers published to the driver are chip addresses, never host pointers.
constexpr size_t Shared = Bcm4356::TcmSize - 0x10000;
constexpr size_t RingInfo = Shared + 0x100, RingMem = Shared + 0x200;
constexpr size_t H2dMailbox = Shared + 0x700, D2hMailbox = Shared + 0x704;
constexpr size_t SharedPointer = Bcm4356::TcmSize - 4;
constexpr size_t indices(unsigned array) { return Shared + 0x300 + array * 0x100; }
constexpr size_t host_indices(unsigned array) { return RingInfo + 20 + array * 8; }
constexpr unsigned MaxEvents = 64, MaxIoctl = 8192;
constexpr uint32_t MailboxInterrupt = 1u << 8, CompletionInterrupt = 1u << 16;
constexpr DmaClient Afi = DmaClient::Afi;

enum Message : uint8_t {
  FlowCreate = 3, FlowDelete = 5, FlowFlush = 7, Ioctl = 9, Ack = 10,
  ResponseBuffer = 11, IoctlDone = 12, EventBuffer = 13, Event = 14,
  Tx = 15, TxStatus = 16, RxBuffer = 17, RxComplete = 18
};

// Several embedded 64-bit addresses (notably ring_info_t) are unaligned.
template <typename T> T load(const uint8_t *p) {
  T value;
  std::memcpy(&value, p, sizeof(value));
  return value;
}
void put16(uint8_t *p, uint16_t value) { std::memcpy(p, &value, 2); }
void put32(uint8_t *p, uint32_t value) { std::memcpy(p, &value, 4); }

// Preserve a bad address for the AFI fault registers instead of allowing an
// overflowing base+offset to wrap into a valid device mapping.
uint64_t at(uint64_t base, uint64_t offset) {
  return base > UINT64_MAX - offset ? UINT64_MAX : base + offset;
}

std::array<uint8_t, 32> message(uint8_t type, uint8_t iface, uint32_t id) {
  std::array<uint8_t, 32> record{type, iface};
  put32(record.data() + 4, id);
  return record;
}
} // namespace

void Bcm4356Msgbuf::stop() {
  if (tcm)
    put32(tcm + SharedPointer, 0);
  *this = Bcm4356Msgbuf{};
}

void Bcm4356Msgbuf::start(Bcm4356 &chip, DmaBus &bus) {
  stop();
  tcm = chip.tcm();
  dma = &bus;
  std::memset(tcm + Shared, 0, 0x800);
  auto pointer = [&](size_t field, size_t target) {
    put32(tcm + field, Bcm4356::TcmBase + target);
  };
  put32(tcm + Shared, 5 | (1u << 16)); // revision 5, DMA indices supported
  put16(tcm + Shared + 34, 256);
  pointer(Shared + 40, H2dMailbox);
  pointer(Shared + 44, D2hMailbox);
  pointer(Shared + 48, RingInfo);
  pointer(RingInfo, RingMem);
  for (unsigned i = 0; i < 4; ++i)
    pointer(RingInfo + 4 + 4 * i, indices(i));
  put16(tcm + RingInfo + 52, QueueCount);
  for (unsigned i = Control; i <= RxDone; ++i)
    put16(tcm + RingMem + 16 * i, i);
  pointer(SharedPointer, Shared); // Publish last, once the driver can use it.
}

void Bcm4356Msgbuf::power_mailbox() {
  if (!tcm) return;
  uint32_t request = load<uint32_t>(tcm + H2dMailbox);
  put32(tcm + H2dMailbox, 0);
  if (request & 1) { // host entering D3
    put32(tcm + D2hMailbox, 1);
    interrupts |= MailboxInterrupt;
  }
}

Bcm4356Msgbuf::Ring Bcm4356Msgbuf::common(CommonRing id) const {
  const uint8_t *r = tcm + RingMem + 16 * id;
  return {load<uint64_t>(r + 8), load<uint16_t>(r + 4), load<uint16_t>(r + 6)};
}

bool Bcm4356Msgbuf::index(Index which, unsigned slot, uint16_t &value) const {
  uint64_t host = load<uint64_t>(tcm + host_indices(which));
  if (host)
    return dma->read(Afi, at(host, 4 * slot), &value, sizeof(value));
  value = load<uint16_t>(tcm + indices(which) + 4 * slot);
  return true;
}

// A batch retires one submission, with up to two completions (IOCTL ACK +
// reply, or TX + RX). All guest DMA writes are resolved in a single walk
// before any index, mailbox state, posted buffer or command state changes.
struct Bcm4356Msgbuf::Batch {
  struct Update { Index which; unsigned slot; uint16_t value; };
  std::vector<Update> updates;
  std::vector<DmaWrite> writes;
  bool notify = false;
};

bool Bcm4356Msgbuf::post(Batch &batch, CommonRing id, const Record &item,
                         const Record *second) {
  const Ring ring = common(id);
  const unsigned slot = id - ControlDone;
  const unsigned minimum = id == TxDone ? 12 : 20;
  uint16_t wr, rd;
  if (!ring.base || ring.count < 2 || ring.stride < minimum ||
      ring.stride > item.size() || !index(CompleteWrite, slot, wr) ||
      !index(CompleteRead, slot, rd) || wr >= ring.count || rd >= ring.count)
    return false;
  const unsigned free = (rd + ring.count - wr - 1) % ring.count;
  if (free < (second ? 2u : 1u))
    return false;
  for (const Record *rec : {&item, second}) {
    if (!rec) break;
    batch.writes.push_back({at(ring.base, wr * ring.stride), rec->data(), ring.stride});
    wr = (wr + 1) % ring.count;
  }
  batch.updates.push_back({CompleteWrite, slot, wr});
  batch.notify = true;
  return true;
}

bool Bcm4356Msgbuf::commit(Batch &batch) {
  for (const auto &u : batch.updates) {
    const uint64_t host = load<uint64_t>(tcm + host_indices(u.which));
    if (host)
      batch.writes.push_back({at(host, 4 * u.slot), &u.value, sizeof(u.value)});
  }
  if (!dma->writev(Afi, batch.writes.data(), batch.writes.size()))
    return false;
  for (const auto &u : batch.updates) {
    if (!load<uint64_t>(tcm + host_indices(u.which)))
      put16(tcm + indices(u.which) + 4 * u.slot, u.value);
  }
  if (batch.notify)
    interrupts |= CompletionInterrupt;
  return true;
}

bool Bcm4356Msgbuf::finish_response(Batch &batch, Response &response,
                                    const Record *ack) {
  const Buffer &out = responses.front();
  auto &record = response.completion;
  auto &reply = response.reply;
  size_t size = std::min<size_t>(reply.data.size(), out.size);
  put32(record.data() + 4, out.id);
  put16(record.data() + 12, size);
  batch.writes.push_back({out.address, reply.data.data(), size});
  if (!post(batch, ControlDone, ack ? *ack : record, ack ? &record : nullptr) ||
      !commit(batch))
    return false;
  responses.pop_front();
  wl = response.next;
  for (auto &frame : reply.events)
    events.push_back(std::move(frame));
  return true;
}

bool Bcm4356Msgbuf::flush() {
  if (pending && !responses.empty()) {
    Batch batch;
    if (!finish_response(batch, *pending, nullptr))
      return false;
    pending.reset();
  }
  while (!event_buffers.empty() && !events.empty()) {
    Batch batch;
    const auto &out = event_buffers.front();
    const auto &frame = events.front();
    size_t size = std::min<size_t>(frame.size(), out.size);
    auto event = message(Event, 0, out.id);
    put16(event.data() + 12, size);
    batch.writes.push_back({out.address, frame.data(), size});
    if (!post(batch, ControlDone, event) || !commit(batch))
      return false;
    event_buffers.pop_front();
    events.pop_front();
  }
  return true;
}

bool Bcm4356Msgbuf::control(Batch &batch, const uint8_t *p, size_t size) {
  const uint32_t request = load<uint32_t>(p + 4);
  switch (p[0]) {
  case ResponseBuffer:
  case EventBuffer: {
    if (size < 24) return false;
    auto &queue = p[0] == ResponseBuffer ? responses : event_buffers;
    Buffer buffer{request, load<uint16_t>(p + 8), load<uint64_t>(p + 16)};
    if (!buffer.size || queue.size() >= (p[0] == ResponseBuffer ? 16u : MaxEvents)
        || !commit(batch))
      return false;
    queue.push_back(buffer);
    return true;
  }
  case Ioctl: {
    if (pending || size < 32) return false;
    const uint32_t cmd = load<uint32_t>(p + 8);
    const unsigned in = load<uint16_t>(p + 14);
    const unsigned out = std::min<unsigned>(MaxIoctl, load<uint16_t>(p + 16));
    if (in > MaxIoctl) return false;
    Bytes input(in);
    if (!dma->read(Afi, load<uint64_t>(p + 24), input.data(), input.size()))
      return false;
    Response response{wl, {}, message(IoctlDone, p[1], 0)};
    response.reply = response.next.command(cmd, input.data(), input.size(), out);
    auto &reply = response.reply;
    if (events.size() + reply.events.size() > MaxEvents) return false;
    if (reply.data.size() > out) reply.data.resize(out);
    put16(response.completion.data() + 8, reply.status);
    put16(response.completion.data() + 14, load<uint16_t>(p + 12));
    put32(response.completion.data() + 16, cmd);
    auto ack = message(Ack, p[1], request);
    put32(ack.data() + 12, cmd);
    if (!responses.empty() && common(ControlDone).count > 2)
      return finish_response(batch, response, &ack);
    // The host can post the response buffer after seeing the ACK. A
    // two-slot ring likewise needs the host to retire the ACK first.
    if (!post(batch, ControlDone, ack) || !commit(batch)) return false;
    pending = std::move(response);
    return true;
  }
  case FlowCreate:
  case FlowDelete:
  case FlowFlush: {
    const bool create = p[0] == FlowCreate;
    if (size < (create ? 40u : 10u)) return false;
    const unsigned id = load<uint16_t>(p + (create ? 22 : 8));
    bool valid = id >= 2 && id < flows.size();
    Ring ring;
    auto result = message(p[0] + 1, p[1], request);
    if (valid && create) {
      ring = {load<uint64_t>(p + 32), load<uint16_t>(p + 28), load<uint16_t>(p + 30)};
      valid = !flows[id].count && ring.base && ring.count >= 2 &&
              ring.stride >= 44 && ring.stride <= 64;
      if (valid) batch.updates.push_back({SubmitRead, id, 0});
    } else if (valid && flows[id].count) {
      uint16_t rd;
      if (!index(SubmitRead, id, rd) || rd >= flows[id].count) return false;
      if (p[0] == FlowFlush) {
        // Discard TX requests still waiting for receive buffers. Retire
        // them only if the corresponding flush completion can be written.
        if (!index(SubmitWrite, id, rd) || rd >= flows[id].count) return false;
        batch.updates.push_back({SubmitRead, id, rd});
      }
      put16(result.data() + 12, rd);
    } else {
      valid = false;
    }
    put16(result.data() + 8, valid ? 0 : 5);
    put16(result.data() + 10, id);
    if (!post(batch, ControlDone, result) || !commit(batch)) return false;
    if (valid && p[0] != FlowFlush) flows[id] = ring;
    return true;
  }
  default:
    return false;
  }
}

bool Bcm4356Msgbuf::transmit(Batch &batch, unsigned id, const uint8_t *p) {
  if (p[0] != Tx) return false;
  auto sent = message(TxStatus, p[1], load<uint32_t>(p + 4));
  put16(sent.data() + 10, id);
  const unsigned payload = load<uint16_t>(p + 42);
  if (!wl.linked() || payload > 1500) {
    put16(sent.data() + 8, 1);
    return post(batch, TxDone, sent) && commit(batch);
  }
  if (receive.empty()) return false;
  Bytes frame(14 + payload);
  std::memcpy(frame.data(), p + 8, 14);
  if (!dma->read(Afi, load<uint64_t>(p + 32), frame.data() + 14, payload) ||
      !wl.loopback(frame.data(), frame.size()))
    return false;
  const auto &out = receive.front();
  auto rx = message(RxComplete, 0, out.id);
  const size_t size = std::min<size_t>(frame.size(), out.size);
  put16(rx.data() + 14, size);
  put16(rx.data() + 18, 1); // Ethernet frame
  batch.writes.push_back({out.address, frame.data(), size});
  if (!post(batch, TxDone, sent) || !post(batch, RxDone, rx) || !commit(batch))
    return false;
  receive.pop_front();
  return true;
}

void Bcm4356Msgbuf::consume(unsigned id, Ring ring, unsigned &budget) {
  const unsigned minimum = id == Control ? 10 : id == RxPost ? 32 : 44;
  if (!ring.base || ring.count < 2 || ring.stride < minimum || ring.stride > 64)
    return;
  uint16_t wr, rd;
  if (!index(SubmitWrite, id, wr) || !index(SubmitRead, id, rd) ||
      wr >= ring.count || rd >= ring.count)
    return;
  while (rd != wr && budget) {
    --budget;
    uint8_t item[64]{};
    if (!dma->read(Afi, at(ring.base, rd * ring.stride), item, ring.stride))
      return;
    rd = (rd + 1) % ring.count;
    Batch batch;
    batch.updates.push_back({SubmitRead, id, rd});
    if (id == Control) {
      if (!control(batch, item, ring.stride) || !flush()) return;
    } else if (id == RxPost) {
      Buffer buffer{load<uint32_t>(item + 4), load<uint16_t>(item + 10),
                    load<uint64_t>(item + 24)};
      if (item[0] != RxBuffer || !buffer.size || receive.size() >= 256 ||
          !commit(batch))
        return;
      receive.push_back(buffer);
    } else if (!transmit(batch, id, item)) {
      return;
    }
  }
}

void Bcm4356Msgbuf::doorbell() {
  if (!tcm) return;
  // Limit synchronous work even if a guest supplies many long flow rings.
  unsigned budget = 4096;
  if (flush()) consume(Control, common(Control), budget);
  consume(RxPost, common(RxPost), budget);
  for (unsigned id = 2; id < flows.size() && budget; ++id)
    consume(id, flows[id], budget);
}
