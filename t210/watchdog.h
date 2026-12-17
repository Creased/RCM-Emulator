#pragma once

#include <cstdint>

// Tegra210 WDT0..4 count pulses from the same guest timers that feed ICTLR.
// The BPMP timer block owns the clocks and passes on even coalesced pulses.
class Watchdog {
public:
  struct Reset {
    int index = -1;
    uint64_t at = UINT64_MAX;
  };

  bool read(uint32_t off, uint32_t &value) const;
  bool write(uint32_t off, uint32_t value);
  uint32_t sources() const;
  uint32_t irq_mask() const;
  void pulses(unsigned source, uint64_t first_us, uint32_t interval_us,
              uint64_t count, Reset &reset);

private:
  struct Counter {
    uint32_t config = 0, command = 0, unlock = 0;
    uint32_t pulses = 0; // source expirations since the last START
    bool enabled = false;
    uint32_t period() const;
    uint32_t status() const;
    unsigned source() const { return config & 15; }
  };
  static constexpr unsigned Count = 5;
  Counter counters[Count];
};
