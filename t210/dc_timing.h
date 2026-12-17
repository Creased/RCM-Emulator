#pragma once

#include <cstdint>

// One display head. Time is the shared guest clock in microseconds. The
// caller forwards changes in frames to host1x and the level from irq() to
// the GIC. Neither depends on a host window or the SDL refresh rate.
struct DcTiming {
  uint64_t frames = 0;
  uint64_t next_us = 0; // Deadline for the next frame, zero while idle.
  uint32_t command = 0, active = 0;
  uint32_t status = 0, mask = 0, enable = 0;
  bool command_written = false, active_written = false;

  uint32_t mode() const { return (command >> 5) & 3; }
  bool scanning() const { return next_us != 0; }
  bool dimensions_valid() const {
    return (active & 0x1FFFu) && ((active >> 16) & 0x1FFFu);
  }
  bool irq() const { return (status & enable & mask) != 0; }

  void tick(uint64_t now_us);
  // Word indices, as in the Tegra DC register definitions. A handled
  // STATE_CONTROL write must also be passed to the window latch logic.
  bool write(uint32_t index, uint32_t value, uint64_t now_us);

private:
  uint64_t clock_us = 0;
  uint32_t phase = 0; // Fraction of the current frame in millionths.
  uint64_t pending = 0;
  bool implicit = false;

  void schedule();
};
