#include "dc_timing.h"

#include <algorithm>

namespace {
constexpr uint32_t Hz = 60;
constexpr uint32_t Second = 1000000;
constexpr uint32_t Continuous = 1, NonContinuous = 2;
constexpr uint32_t FrameEnd = 1u << 1, VBlank = 1u << 2;
constexpr uint32_t HostTrigger = 1u << 24;
} // namespace

void DcTiming::schedule() {
  if (mode() == Continuous || pending)
    next_us = clock_us + (Second - phase + Hz - 1) / Hz;
  else {
    phase = 0;
    next_us = 0;
  }
}

void DcTiming::tick(uint64_t now_us) {
  // CPU0 can briefly trail the BPMP when taking over the bus. Never
  // subtract that interval from the frame clock or count it twice.
  if (now_us <= clock_us)
    return;
  uint64_t elapsed = now_us - clock_us;
  clock_us = now_us;
  if (!scanning())
    return;

  // Carry sub-microsecond precision. A large guest sleep can cross many
  // frames, all of which count for syncpoints even if status is already set.
  uint32_t fraction = phase + (elapsed % Second) * Hz;
  uint64_t due = (elapsed / Second) * Hz + fraction / Second;
  phase = fraction % Second;
  if (!due)
    return;
  if (mode() == NonContinuous) {
    due = std::min(due, pending);
    pending -= due;
    implicit = false;
  }
  frames += due;
  // ENABLE selects events to latch. MASK gates delivery independently, so
  // a polling payload can still observe events while the GIC line is low.
  status |= enable & (FrameEnd | VBlank);
  schedule();
}

bool DcTiming::write(uint32_t index, uint32_t value, uint64_t now_us) {
  // Account for an event exactly on the boundary before a W1C or mode change.
  tick(now_us);
  switch (index) {
  case 0x032: { // DISPLAY_COMMAND
    uint32_t old_mode = mode();
    command = value;
    command_written = true;
    if (mode() != old_mode) {
      phase = 0;
      implicit = mode() == NonContinuous;
      pending = implicit ? 1 : 0;
      schedule(); // STOP cancels pending frames, preserving latched status.
    }
    return true;
  }
  case 0x037: status &= ~value; return true; // INT_STATUS, W1C
  case 0x038: mask = value; return true;     // INT_MASK, 1 passes the source
  case 0x039: enable = value; return true;   // INT_ENABLE
  case 0x041: // STATE_CONTROL. NC_HOST_TRIG is a self-clearing strobe.
    if ((value & HostTrigger) && mode() == NonContinuous) {
      // Entering NC starts one frame. A trigger for that first frame
      // consumes the implicit request. Each later strobe adds one more.
      if (implicit)
        implicit = false;
      else
        ++pending;
      schedule();
    }
    return true;
  case 0x409: // DISP_ACTIVE
    active = value;
    active_written = true;
    return true;
  default:
    return false;
  }
}
