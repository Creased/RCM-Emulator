// Offline msgbuf v5 tests. Follow the published TCM pointers as a driver does.
#include "t210/bcm4356.h"
#include "t210/bcm4356_msgbuf.h"
#include "t210/dma_bus.h"
#include "t210/memory_map.h"

#include <array>
#include <cstdio>
#include <cstdlib>

namespace {
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

enum Index { SubmitWrite, SubmitRead, DoneWrite, DoneRead };
constexpr uint32_t Done = 0x200, Output = 0x400, Interrupt = 1u << 16;
constexpr uint32_t Request = 0x12345678, Cookie = 0xABCDEF12;

struct Host {
  Bcm4356 chip;
  Bcm4356Msgbuf bus;
  DmaBus dma;
  std::array<uint8_t, 4096> mem{};
  uint32_t info, rings, indices[4];

  Host() {
    dma.bind(nullptr, 0, mem.data(), mem.size());
    start();
  }
  void start() {
    mem.fill(0);
    bus.start(chip, dma);
    auto shared = chip.bar2_read(Bcm4356::TcmBase + Bcm4356::TcmSize - 4);
    CHECK((chip.bar2_read(shared) & 255) == 5);
    info = chip.bar2_read(shared + 48);
    rings = chip.bar2_read(info);
    for (unsigned i = 0; i < 4; ++i) indices[i] = chip.bar2_read(info + 4 + 4 * i);
    chip.bar2_write(rings + 4, (40 << 16) | 4); // Control, four entries.
    chip.bar2_write(rings + 8, DRAM_BASE);
    chip.bar2_write(rings + 32 + 4, (24 << 16) | 4); // Control completion.
    chip.bar2_write(rings + 32 + 8, DRAM_BASE + Done);
  }
  uint32_t index(Index which) const { return chip.bar2_read(indices[which], 2); }
  void set(Index which, uint16_t value) { chip.bar2_write(indices[which], value, 2); }
  void put(unsigned at, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) mem[at + i] = uint8_t(value >> (8 * i));
  }
  uint32_t get(unsigned at) const {
    uint32_t value = 0;
    for (unsigned i = 0; i < 4; ++i) value |= uint32_t(mem[at + i]) << (8 * i);
    return value;
  }
  void flow(unsigned id) {
    put(0, 3); // FLOW_RING_CREATE
    put(4, Request);
    put(22, id);
    put(28, (48 << 16) | 4);
    put(32, DRAM_BASE + 0x800);
    set(SubmitWrite, 1);
  }
  void blocked() {
    auto rd = index(SubmitRead), wr = index(DoneWrite);
    auto before = mem;
    bus.doorbell();
    CHECK(mem == before && index(SubmitRead) == rd && index(DoneWrite) == wr);
    CHECK(!bus.status());
  }
};

void ring_boundaries() {
  Host h;
  h.flow(2);
  for (auto off : {h.rings, h.rings + 32}) {
    for (auto field : {4u, 6u, 8u}) { // count, stride, base
      unsigned size = field == 8 ? 4 : 2;
      auto saved = h.chip.bar2_read(off + field, size);
      h.chip.bar2_write(off + field, 0, size);
      h.blocked();
      if (field == 6) {
        h.chip.bar2_write(off + field, 8, size);
        h.blocked();
        h.chip.bar2_write(off + field, 65, size);
        h.blocked();
      }
      h.chip.bar2_write(off + field, saved, size);
    }
  }
  for (auto which : {SubmitRead, SubmitWrite, DoneRead, DoneWrite}) {
    auto saved = h.index(which);
    h.set(which, 4);
    h.blocked();
    h.set(which, saved);
  }
  h.set(DoneWrite, 3); // One slot is reserved. The ring is full until rd moves.
  h.blocked();
  h.set(DoneRead, 1);
  h.bus.doorbell();
  CHECK(h.index(SubmitRead) == 1 && h.index(DoneWrite) == 0);
  CHECK(h.mem[Done + 72] == 4 && h.get(Done + 76) == Request);
  CHECK(h.bus.status() == Interrupt);
  h.bus.acknowledge(Interrupt);
  h.blocked(); // Repeating the doorbell cannot produce a second completion.
}

void invalid_flows() {
  for (unsigned id : {0u, 1u, 42u, 65535u}) {
    Host h;
    h.flow(id);
    h.bus.doorbell();
    CHECK(h.index(SubmitRead) == 1 && h.index(DoneWrite) == 1);
    CHECK(h.mem[Done] == 4 && h.get(Done + 4) == Request);
    CHECK(h.get(Done + 8) == ((id << 16) | 5));
  }
}

void flush_then_delete() {
  Host h;
  h.flow(2);
  h.bus.doorbell();
  CHECK(h.index(SubmitRead) == 1 && h.index(DoneWrite) == 1);
  h.bus.acknowledge(Interrupt);
  const auto flow_wr = h.indices[SubmitWrite] + 8;
  const auto flow_rd = h.indices[SubmitRead] + 8;
  // Two TX descriptors are outstanding across wrap. A blocked completion
  // cannot discard them. After retry, none may survive the flush.
  h.chip.bar2_write(flow_rd, 3);
  h.chip.bar2_write(flow_wr, 1);
  h.put(40, 7); // FLOW_RING_FLUSH
  h.put(48, 2);
  h.set(SubmitWrite, 2);
  h.set(DoneRead, 2); // full
  h.blocked();
  CHECK(h.chip.bar2_read(flow_rd) == 3);
  h.set(DoneRead, 1);
  h.bus.doorbell();
  CHECK(h.index(DoneWrite) == 2 && h.chip.bar2_read(flow_rd) == 1);
  CHECK(h.mem[Done + 24] == 8 && h.get(Done + 24 + 12) == 1);
  h.put(80, 5); // FLOW_RING_DELETE
  h.put(88, 2);
  h.set(SubmitWrite, 3);
  h.bus.doorbell();
  CHECK(h.mem[Done + 48] == 6 && h.get(Done + 48 + 8) == (2u << 16));
  h.put(120, 7); // Flushing the deleted ID must report invalid ring.
  h.put(128, 2);
  h.set(SubmitWrite, 0);
  h.bus.doorbell();
  CHECK(!h.index(DoneWrite) && h.get(Done + 72 + 8) == ((2u << 16) | 5));
}

void delayed_response(bool reset) {
  Host h;
  h.put(0, 9); // IOCTLPTR_REQ, GET_MAGIC (command 0), no input.
  h.put(4, Request);
  h.put(12, 0x3456);
  h.put(16, 4);
  h.set(SubmitWrite, 1);
  h.bus.doorbell();
  CHECK(h.index(SubmitRead) == 1 && h.index(DoneWrite) == 1);
  CHECK(h.mem[Done] == 10 && h.get(Done + 4) == Request && h.bus.status() == Interrupt);
  if (reset) {
    h.bus.stop();
    h.chip.reset();
    h.blocked();
    h.start();
  } else {
    h.set(DoneRead, 1);
    h.bus.acknowledge(Interrupt);
    h.blocked();
  }
  unsigned slot = reset ? 0 : 1;
  h.put(40 * slot, 11); // IOCTLRESP_BUF_POST
  h.put(40 * slot + 4, Cookie);
  h.put(40 * slot + 8, 512);
  h.put(40 * slot + 16, DRAM_BASE + Output);
  h.set(SubmitWrite, slot + 1);
  h.bus.doorbell();
  CHECK(h.index(SubmitRead) == slot + 1);
  if (reset) {
    CHECK(!h.index(DoneWrite) && !h.bus.status() && !h.get(Output));
  } else {
    CHECK(h.index(DoneWrite) == 2 && h.bus.status() == Interrupt);
    CHECK(h.mem[Done + 24] == 12 && h.get(Done + 28) == Cookie);
    CHECK(h.get(Done + 36) == 0x34560004 && h.get(Output) == 0x14E46C77);
  }
}

void two_slot_completion() {
  Host h;
  h.chip.bar2_write(h.rings + 32 + 4, 2, 2);
  h.put(0, 11); // Prepost the response buffer.
  h.put(4, Cookie);
  h.put(8, 512);
  h.put(16, DRAM_BASE + Output);
  h.put(40, 9); // GET_MAGIC requires two completion records.
  h.put(44, Request);
  h.put(56, 4);
  h.set(SubmitWrite, 2);
  h.bus.doorbell();
  CHECK(h.index(SubmitRead) == 2 && h.index(DoneWrite) == 1);
  CHECK(h.mem[Done] == 10 && !h.get(Output));
  h.bus.acknowledge(Interrupt);
  h.blocked(); // ACK still occupies the only usable slot.
  h.set(DoneRead, 1);
  h.bus.doorbell();
  CHECK(!h.index(DoneWrite) && h.bus.status() == Interrupt);
  CHECK(h.mem[Done + 24] == 12 && h.get(Done + 28) == Cookie);
  CHECK(h.get(Output) == 0x14E46C77);
}

void dma_faults() {
  Host h;
  h.flow(2);
  uint32_t bad = DRAM_BASE + h.mem.size(), status;
  auto host_index = h.info + 20 + 8 * DoneRead;
  h.chip.bar2_write(host_index, bad);
  h.blocked();
  CHECK(h.dma.mc_read(8, status) && (status & 0x100FF) == 14); // AFI read
  h.dma.mc_write(0, ~0u);
  h.chip.bar2_write(host_index, 0);
  h.chip.bar2_write(h.rings + 32 + 8, bad - 4); // Last 20 bytes outside RAM.
  h.blocked();
  CHECK(h.dma.mc_read(8, status) && (status & 0x100FF) == (0x10000 | 49));
  h.chip.bar2_write(h.rings + 32 + 8, DRAM_BASE + Done);
  h.bus.doorbell();
  CHECK(h.index(SubmitRead) == 1 && h.index(DoneWrite) == 1);
  CHECK(h.get(Done + 8) == (2u << 16));
}
} // namespace

int main() {
  ring_boundaries();
  invalid_flows();
  flush_then_delete();
  delayed_response(false);
  delayed_response(true);
  two_slot_completion();
  dma_faults();
  std::puts("wifi transport: PASS");
}
