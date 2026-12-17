// Standalone register and guest-clock checks for the two display heads.
#include "t210/dc_timing.h"

#include <cassert>
#include <cstdio>
#include <initializer_list>

namespace {
constexpr uint32_t Command = 0x032, Status = 0x037, Mask = 0x038;
constexpr uint32_t Enable = 0x039, Control = 0x041, Active = 0x409;
constexpr uint32_t Continuous = 1u << 5, Single = 2u << 5, Trigger = 1u << 24;
constexpr uint32_t End = 1u << 1, Blank = 1u << 2, Both = End | Blank;

void continuous() {
  DcTiming dc;
  constexpr uint64_t t = (1ULL << 32) + 1234;
  dc.tick(t);
  assert(!dc.command_written && !dc.active_written && !dc.scanning());
  assert(!dc.irq() && !dc.frames && !dc.status && !dc.dimensions_valid());
  assert(!dc.write(0x042, 0x10, t)); // WINDOW_HEADER belongs to the MMIO handler.
  dc.write(Active, 720, t);
  assert(dc.active_written && !dc.dimensions_valid());
  dc.write(Active, (1280u << 16) | 0x2000, t); // H_ACTIVE is 13 bits.
  assert(!dc.dimensions_valid());
  dc.write(Active, (1280u << 16) | 720, t);
  assert(dc.dimensions_valid() && !dc.scanning());
  dc.write(Command, Continuous, t);
  assert(dc.command_written && dc.mode() == 1 && dc.next_us == t + 16667);
  dc.write(Command, Continuous | 1, t + 8000); // Keep the frame phase.
  dc.tick(t + 16666);
  assert(!dc.frames && dc.next_us == t + 16667);
  dc.tick(t + 16667);
  assert(dc.frames == 1 && dc.next_us == t + 33334);
  dc.tick(t + 16000); // CPU0 trails the BPMP.
  dc.tick(t + 16667);
  assert(dc.frames == 1 && dc.next_us == t + 33334);
  dc.tick(t + 33334);
  assert(dc.frames == 2 && dc.next_us == t + 50000);
  dc.tick(t + 1000000);
  assert(dc.frames == 60 && dc.next_us == t + 1016667);
  assert(!dc.status); // Timing is independent of interrupt enable.
  dc.write(Command, 0, t + 1050000);
  assert(dc.frames == 63 && !dc.scanning());
  dc.tick(t + 5000000);
  assert(dc.frames == 63);
}

void interrupts() {
  DcTiming dc;
  dc.write(Command, Continuous, 0);
  dc.write(Mask, Both, 0);
  dc.write(Enable, End, 16667); // First event occurred while disabled.
  assert(!dc.irq() && !dc.status);
  dc.tick(33334);
  assert(dc.status == End && dc.irq());
  dc.write(Enable, Blank, 33334);
  assert(dc.status == End && !dc.irq());
  dc.write(Mask, 0, 33334);
  dc.tick(50000);
  assert(dc.status == Both && !dc.irq());
  dc.write(Mask, Blank, 50000);
  assert(dc.irq());
  dc.write(Status, Blank, 50000);
  assert(dc.status == End && !dc.irq());
  dc.write(Enable, Both, 50000);
  dc.write(Status, ~0u, 66667); // W1C on the exact next boundary.
  assert(!dc.status && !dc.irq());
  dc.write(Command, 0, 83334);
  assert(!dc.scanning() && dc.status == Both && dc.irq());
  dc.write(Status, Both, 83334);
  assert(!dc.status && !dc.irq());
}

void one_shot() {
  DcTiming a, b;
  for (auto *dc : {&a, &b}) {
    dc->write(Enable, Both, 0);
    dc->write(Mask, Both, 0);
  }
  a.write(Command, Continuous, 0);
  b.write(Control, Trigger, 0); // Strobes while stopped are ignored.
  assert(!b.scanning());
  b.write(Command, Single, 1000);
  b.write(Control, Trigger | 3, 1000);
  b.write(Control, Trigger, 1000);
  b.write(Control, 3, 1000); // General and window activation only.
  assert(b.next_us == 17667);
  for (uint64_t t : {17667u, 34334u}) {
    b.tick(t - 1);
    assert(!b.irq());
    b.tick(t);
    assert(b.irq() && b.status == Both);
    b.write(Status, Both, t);
    assert(!b.irq());
  }
  assert(!b.scanning() && b.mode() == 2 && b.frames == 2);
  b.tick(1000000);
  a.tick(1000000);
  assert(a.irq() && a.frames == 60 && !b.irq() && b.frames == 2);

  b.write(Control, Trigger, 1000000);
  assert(b.next_us == 1016667);
  b.tick(2000000); // A long wait consumes exactly the outstanding request.
  assert(b.frames == 3 && !b.scanning());
  b.write(Control, Trigger, 2000000);
  b.write(Command, 0, 2001000); // Cancel before the boundary.
  b.tick(3000000);
  assert(!b.scanning() && b.frames == 3);
  b.write(Command, Single, 3000000); // Entry alone requests a frame.
  b.tick(3016667);
  assert(!b.scanning() && b.frames == 4);
  b = DcTiming{};
  assert(!b.command_written && !b.frames && !b.irq() && !b.status && !b.next_us);
  assert(a.irq() && a.frames == 60);
}
} // namespace

int main() {
  continuous();
  interrupts();
  one_shot();
  std::puts("display timing: PASS");
}
