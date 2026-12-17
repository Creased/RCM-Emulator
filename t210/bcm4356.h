#pragma once

#include <array>
#include <cstdint>
#include <vector>

// Chip-local state. The PCIe endpoint owns BAR placement, the two window
// selectors, link and power checks, and interrupt delivery to the host.
class Bcm4356 {
public:
  static constexpr uint32_t Bar0Size = 0x8000, Bar2Size = 0x400000;
  static constexpr uint32_t TcmBase = 0x180000, TcmSize = 0xC0000;

  struct Hooks {
    // Aligned offsets within the PCIe core. Return false for ordinary
    // register storage. Partial writes have data in the selected byte lanes.
    bool (*read)(uint32_t off, uint32_t &value) = nullptr;
    bool (*write)(uint32_t off, uint32_t value, uint32_t mask) = nullptr;
    void (*run)(bool running) = nullptr;
  };

  Bcm4356();
  void bind(Hooks h) { hooks = h; }
  void reset(); // Retains hooks and the TCM allocation. Caller resets transport.
  uint8_t *tcm() { return ram.data() + TcmBase; }

  uint32_t bar0_read(uint32_t off, uint32_t win, uint32_t win2, unsigned size = 4) const;
  void bar0_write(uint32_t off, uint32_t value, uint32_t win, uint32_t win2, unsigned size = 4);
  uint32_t bar2_read(uint32_t off, unsigned size = 4) const;
  void bar2_write(uint32_t off, uint32_t value, unsigned size = 4);

private:
  struct Core {
    std::array<uint32_t, 0x1000 / 4> regs{};
    uint32_t clock = 1, reset = 0;
  };
  Hooks hooks;
  std::vector<uint8_t> ram;
  std::array<Core, 4> cores;
  std::array<uint32_t, (Bar0Size - 0x4000) / 4> scratch;
  bool halted = false, running = false;

  uint32_t read_word(uint32_t address) const;
  void write_word(uint32_t address, uint32_t value, uint32_t mask);
  void update_cr4();
};
