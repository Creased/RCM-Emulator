#pragma once

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <vector>

class WriteTracker;

enum class DmaClient {
  Usb2, Xusb, Sdmmc1, Sdmmc4, Afi, Vic, Ape,
  DcA, DcB, DcC, DcD, DcT, DcbA, DcbB, DcbC, DcCursor, DcbCursor, Gpu, Count
};

struct DmaWrite {
  uint64_t address;
  const void *src;
  size_t count;
};

// Device addresses are independent of both CPU address spaces. The emulator
// thread owns this bus, its MC registers and the lifetime of the RAM mappings.
class DmaBus {
public:
  void bind(uint8_t *iram, size_t iram_size, uint8_t *dram, size_t dram_size);
  // Optional second DRAM bank at 4 GiB. Call after bind(), which detaches it.
  void bind_high(uint8_t *dram_high, size_t size);
  void reset();
  void set_irq(void (*callback)(bool));
  void track_writes(WriteTracker *tracker) { writes_ = tracker; }
  bool mc_read(uint32_t offset, uint32_t &value) const;
  bool mc_write(uint32_t offset, uint32_t value);

  bool translated(DmaClient client, bool write = false) const;
  bool check(DmaClient client, uint64_t address, size_t count, bool write);
  // One host page base per 4 KiB page touched, including partial ends.
  // Empty on failure. Use only the requested bytes and direction, within
  // one device operation and without intervening table or register changes.
  bool map_pages(DmaClient client, uint64_t address, size_t count, bool write,
                 std::vector<uint8_t *> &pages);
  // The A9 can map an entire page with both permissions only if the
  // opposite direction reaches the same RAM. A probe must not raise an IRQ.
  bool aliases_page(DmaClient client, uint32_t page, bool write, const uint8_t *ram);
  bool read(DmaClient client, uint64_t address, void *dst, size_t count);
  bool write(DmaClient client, uint64_t address, const void *src, size_t count);
  // Resolve the entire batch before committing any data or completion records.
  bool writev(DmaClient client, const DmaWrite *writes, size_t count);
  bool writev(DmaClient client, std::initializer_list<DmaWrite> writes) {
    return writev(client, writes.begin(), writes.size());
  }

private:
  WriteTracker *writes_ = nullptr;
  struct Registers {
    uint32_t status = 0, mask = 0, captured = 0, error = 0, error_address = 0;
    uint32_t config = 0, asid = 0;
    uint32_t tlb_config = 0, ptc_config = 0, ptc_flush_hi = 0;
    uint32_t ptb[128]{};
    uint32_t client_asid[size_t(DmaClient::Count)]{};
    uint32_t translate[5] = {0xF0E3C07E, 0x38660800, 0x04F37CD0, 0xCF0C30FF,
                             0x000000FF};
  } regs;
  struct Translation {
    uint64_t pa = 0;
    uint32_t va = 0, mask = 0, attrs = 0, asid = 0; // zero mask means invalid
  };
  struct TableLine {
    uint64_t address = UINT64_MAX;
    uint32_t words[16]{};
  };
  static constexpr unsigned TlbLines = 48, PtcLines = 64;
  Translation tlb[TlbLines];
  TableLine ptc[PtcLines];
  unsigned next_tlb = 0, next_ptc = 0;
  void (*irq)(bool) = nullptr;
  void update_irq() const;
  void flush_tlb(uint32_t command);
  void flush_ptc(uint32_t command);
  struct Window {
    uint8_t *data = nullptr;
    size_t size = 0;
  } iram, dram, dram_high;
  struct Span {
    uint8_t *ram;
    const uint8_t *src;
    size_t size;
  };
  Window physical(uint64_t address) const;
  bool table_entry(uint32_t table, unsigned index, uint32_t &entry);
  bool walk(uint32_t asids, uint64_t iova, bool write, uint64_t &address,
            size_t &length, uint32_t &attrs);
  bool resolve(DmaClient client, uint64_t address, size_t count, bool write,
               std::vector<Span> *spans, const uint8_t *src);
  bool fault(DmaClient client, uint64_t address, bool write, bool page_fault,
             uint32_t attrs);
};
