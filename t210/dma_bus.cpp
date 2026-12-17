#include "dma_bus.h"
#include "memory_map.h"
#include "write_tracker.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {
// T210 memory controller client IDs also select the direction-specific
// MC_SMMU_TRANSLATION_ENABLE bit. Legacy USB2 stays on the physical AHB path.
struct Route {
  const char *name;
  uint32_t asid_offset;
  unsigned read_id, write_id = 0; // scanout clients only read
};
constexpr Route routes[] = {
    {"USB2", 0, 29, 59}, {"XUSB", 0x28C, 76, 77},
    {"SDMMC1", 0xA94, 96, 100}, {"SDMMC4", 0xAA0, 99, 103},
    {"AFI", 0x238, 14, 49}, {"VIC", 0x284, 108, 109},
    {"APE", 0xAB8, 122, 123},
    {"DISPLAY0A", 0x240, 1}, {"DISPLAY0B", 0x240, 3}, {"DISPLAY0C", 0x240, 5},
    {"DISPLAYD", 0x240, 115}, {"DISPLAYT", 0x240, 90},
    {"DISPLAY0AB", 0x244, 2}, {"DISPLAY0BB", 0x244, 4}, {"DISPLAY0CB", 0x244, 6},
    {"DISPLAYHC", 0x240, 16}, {"DISPLAYHCB", 0x244, 17},
    {"GPU", 0, 88, 89}}; // physical output of the GPU's own page walker
static_assert(sizeof(routes) / sizeof(*routes) == size_t(DmaClient::Count));

constexpr uint32_t Read = 1u << 31, Write = 1u << 30, Nonsecure = 1u << 29;
constexpr uint32_t NextLevel = 1u << 28, Reserved = 0x0FC00000, Pfn = 0x003FFFFF;
constexpr uint64_t AddressLimit = 1ULL << 34;
constexpr uint32_t PageFault = 1u << 10, DecodeError = 1u << 6;
constexpr uint32_t PtcEnable = 1u << 29, MatchAsid = 1u << 31;
constexpr uint32_t PageMask = 0xFFF, SectionMask = 0x3FFFFF;

int enable_bank(uint32_t off) {
  if (off >= 0x228 && off <= 0x234 && !(off & 3))
    return (off - 0x228) / 4;
  return off == 0xB98 ? 4 : -1;
}

int asid_slot(uint32_t off) {
  for (int i = 0; i < int(DmaClient::Count); ++i) {
    if (routes[i].asid_offset && routes[i].asid_offset == off)
      return i;
  }
  return -1;
}
} // namespace

void DmaBus::bind(uint8_t *ip, size_t isize, uint8_t *dp, size_t dsize) {
  iram = {ip, std::min(isize, size_t(IRAM_SIZE))};
  dram = {dp, std::min(dsize, size_t(DRAM_WINDOW_SIZE))};
  bind_high(nullptr, 0);
}

void DmaBus::bind_high(uint8_t *ptr, size_t size) {
  dram_high = {ptr, std::min(size, size_t(DRAM_WINDOW_SIZE))};
  // The page directory and leaf tables themselves can be in this bank.
  flush_tlb(0);
  flush_ptc(0);
}

void DmaBus::reset() {
  regs = Registers{};
  flush_tlb(0);
  flush_ptc(0);
  update_irq();
}

void DmaBus::set_irq(void (*callback)(bool)) {
  irq = callback;
  update_irq();
}

void DmaBus::update_irq() const {
  if (irq)
    irq((regs.status & regs.mask) != 0);
}

// Each ASID names a 32-bit IOVA space. VA match modes 2 and 3 select a
// 4 MiB section and a 16 KiB group of pages, respectively.
void DmaBus::flush_tlb(uint32_t command) {
  unsigned mode = command & 3;
  if (mode == 1)
    return; // reserved
  unsigned asid = (command >> 24) & 127;
  uint32_t mask = mode == 2 ? SectionMask : mode == 3 ? 0x3FFFu : UINT32_MAX;
  for (auto &line : tlb) {
    if ((command & MatchAsid) && line.asid != asid)
      continue;
    if (((line.va ^ (command << 12)) & ~(mask | line.mask)) == 0)
      line.mask = 0;
  }
  if (!command)
    next_tlb = 0;
}

// PTC flushes name a 64-byte physical table atom. Translations already
// installed in the TLB survive until a separate TLB flush.
void DmaBus::flush_ptc(uint32_t command) {
  uint64_t address = (uint64_t(regs.ptc_flush_hi) << 32) | (command & ~63u);
  for (auto &line : ptc)
    if (!(command & 1) || line.address == address)
      line.address = UINT64_MAX;
  if (!(command & 1))
    next_ptc = 0;
}

bool DmaBus::mc_read(uint32_t off, uint32_t &value) const {
  switch (off) {
  case 0x00: value = regs.status; break;
  case 0x04: value = regs.mask; break;
  case 0x08: value = regs.error; break;
  case 0x0C: value = regs.error_address; break;
  case 0x10: value = regs.config; break;
  case 0x14: value = regs.tlb_config; break;
  case 0x18: value = regs.ptc_config; break;
  case 0x1C: value = regs.asid; break;
  case 0x20: value = regs.ptb[regs.asid]; break;
  case 0x30: case 0x34: value = 0; break; // TLB/PTC flush strobes
  case 0x9B8: value = regs.ptc_flush_hi; break;
  default:
    if (int bank = enable_bank(off); bank >= 0) {
      value = regs.translate[bank];
      return true;
    }
    if (int slot = asid_slot(off); slot >= 0) {
      value = regs.client_asid[slot];
      return true;
    }
    return false;
  }
  return true;
}

bool DmaBus::mc_write(uint32_t off, uint32_t value) {
  switch (off) {
  case 0x00: // W1C releases error capture only for the corresponding interrupt.
    regs.status &= ~value;
    regs.captured &= ~value;
    update_irq();
    break;
  case 0x04: regs.mask = value; update_irq(); break;
  case 0x08: case 0x0C: break; // read-only fault capture
  case 0x10:
    if (regs.config != (value & 1)) {
      regs.config = value & 1;
      flush_tlb(0);
      flush_ptc(0);
    }
    break;
  case 0x14:
    if ((regs.tlb_config ^ value) & 63)
      flush_tlb(0);
    regs.tlb_config = value;
    break;
  case 0x18:
    if ((regs.ptc_config ^ value) & PtcEnable)
      flush_ptc(0);
    regs.ptc_config = value;
    break;
  case 0x1C: regs.asid = value & 0x7F; break;
  case 0x20:
    value &= Read | Write | Nonsecure | Pfn;
    if (regs.ptb[regs.asid] != value)
      flush_tlb(MatchAsid | (regs.asid << 24));
    regs.ptb[regs.asid] = value;
    break;
  case 0x30: flush_tlb(value); break;
  case 0x34: flush_ptc(value); break;
  case 0x9B8: regs.ptc_flush_hi = value & 3; break;
  default:
    if (int bank = enable_bank(off); bank >= 0) {
      regs.translate[bank] = value;
      return true;
    }
    // All windows and the cursor of each display head share one ASID
    // register, but each has a different translation-enable bit.
    bool found = false;
    for (size_t i = 0; i < size_t(DmaClient::Count); ++i)
      if (routes[i].asid_offset == off) {
        regs.client_asid[i] = value & 0xFF7F7F7F;
        found = true;
      }
    return found;
  }
  return true;
}

DmaBus::Window DmaBus::physical(uint64_t address) const {
  auto slice = [](const Window &window, uint64_t offset) -> Window {
    if (!window.data || offset >= window.size)
      return {};
    return {window.data + offset, window.size - size_t(offset)};
  };
  if (address >= DRAM_HIGH_BASE)
    return slice(dram_high, address - DRAM_HIGH_BASE);
  if (address >= DRAM_BASE)
    return slice(dram, address - DRAM_BASE);
  return address < IRAM_BASE ? Window{} : slice(iram, address - IRAM_BASE);
}

// Page table fetches are physical. Neither a device mapping nor the CPU MMU
// can redirect them into a peripheral or the CPU's low scratch mapping.
bool DmaBus::table_entry(uint32_t table, unsigned index, uint32_t &entry) {
  uint64_t address = (uint64_t(table & Pfn) << 12) + 4 * index;
  if (regs.ptc_config & PtcEnable) {
    uint64_t base = address & ~63ULL;
    for (const auto &line : ptc) {
      if (line.address == base) {
        entry = line.words[index & 15];
        return true;
      }
    }
    auto atom = physical(base);
    if (atom.size >= 64) {
      auto &line = ptc[next_ptc];
      next_ptc = (next_ptc + 1) % PtcLines;
      line.address = base;
      std::memcpy(line.words, atom.data, sizeof(line.words));
      entry = line.words[index & 15];
      return true;
    }
  }
  auto word = physical(address);
  if (word.size < sizeof(entry))
    return false;
  std::memcpy(&entry, word.data, sizeof(entry));
  return true;
}

bool DmaBus::walk(uint32_t asids, uint64_t iova, bool write, uint64_t &address,
                  size_t &length, uint32_t &attrs) {
  // Each 4 GiB slice selects a separate 7-bit ASID within the client register.
  const unsigned asid = (asids >> (8 * (iova >> 32))) & 0x7F;
  const uint32_t root = regs.ptb[asid];
  const uint32_t required = Nonsecure | (write ? Write : Read);
  const unsigned lines = std::min(TlbLines, regs.tlb_config & 63u);
  const uint32_t va = uint32_t(iova);
  for (unsigned i = 0; i < lines; ++i) {
    const auto &line = tlb[i];
    if (line.mask && line.asid == asid && line.va == (va & ~line.mask)) {
      attrs = line.attrs;
      address = line.pa | (va & line.mask);
      length = std::min(length, size_t(line.mask + 1 - (va & line.mask)));
      return (attrs & required) == required;
    }
  }
  attrs = root & (Read | Write | Nonsecure);
  uint32_t entry;
  if ((attrs & required) != required ||
      !table_entry(root, (iova >> 22) & 1023, entry))
    return false;
  attrs &= entry;
  if ((entry & Reserved) || (attrs & required) != required)
    return false;
  uint32_t mask = SectionMask;
  if (entry & NextLevel) {
    if (!table_entry(entry, (iova >> 12) & 1023, entry))
      return false;
    attrs &= entry;
    if ((entry & Reserved) || (attrs & required) != required)
      return false;
    mask = PageMask;
  }
  const uint64_t base = (uint64_t(entry & Pfn) << 12) & ~uint64_t(mask);
  if (lines) {
    tlb[next_tlb] = {base, va & ~mask, mask, attrs, asid};
    next_tlb = (next_tlb + 1) % lines;
  }
  address = base | (va & mask);
  length = std::min(length, size_t(mask + 1 - (va & mask)));
  return true;
}

bool DmaBus::fault(DmaClient client, uint64_t address, bool write,
                   bool page_fault, uint32_t attrs) {
  const auto &route = routes[size_t(client)];
  // The first failing request owns ERR_STATUS and ERR_ADR until W1C.
  const uint32_t flag = page_fault ? PageFault : DecodeError;
  if (!regs.captured) {
    regs.captured = flag;
    regs.error = ((page_fault ? 6u : 2u) << 28) | (attrs >> 4) |
                 (uint32_t((address >> 32) & 3) << 20) | (uint32_t(write) << 16) |
                 (write ? route.write_id : route.read_id);
    regs.error_address = uint32_t(address);
    std::printf("[dma] %s %s %s at 0x%llX (MC_ERR_STATUS=0x%08X)\n",
                route.name, write ? "write" : "read",
                page_fault ? "SMMU fault" : "decode error",
                static_cast<unsigned long long>(address), regs.error);
  }
  regs.status |= flag;
  update_irq();
  return false;
}

bool DmaBus::translated(DmaClient client, bool write) const {
  size_t index = size_t(client);
  if (index >= size_t(DmaClient::Count) || !regs.config)
    return false;
  const auto &route = routes[index];
  unsigned id = write ? route.write_id : route.read_id;
  return id && route.asid_offset && (regs.client_asid[index] & (1u << 31)) &&
         (regs.translate[id / 32] & (1u << (id % 32)));
}

bool DmaBus::resolve(DmaClient client, uint64_t address, size_t count, bool write,
                     std::vector<Span> *spans, const uint8_t *src) {
  const size_t index = size_t(client);
  if (index >= size_t(DmaClient::Count) || (write && !routes[index].write_id))
    return false;
  if (!count)
    return true;
  const uint32_t asids = regs.client_asid[index];
  const bool translate = translated(client, write);
  if (address >= AddressLimit || count > AddressLimit - address)
    return fault(client, address, write, translate, 0);

  while (count) {
    uint64_t pa = address;
    size_t length = count;
    uint32_t attrs = 0;
    if (translate && !walk(asids, address, write, pa, length, attrs))
      return fault(client, address, write, true, attrs);
    auto window = physical(pa);
    if (!window.size)
      return fault(client, pa, write, false, 0);
    // A physical transfer can straddle 4 GiB in two separate host mappings.
    // Resolve the next byte before any span is committed.
    length = std::min(length, window.size);
    if (spans)
      spans->push_back({window.data, src, length});
    address += length;
    if (src)
      src += length;
    count -= length;
  }
  return true;
}

bool DmaBus::check(DmaClient client, uint64_t address, size_t count, bool write) {
  return resolve(client, address, count, write, nullptr, nullptr);
}

bool DmaBus::map_pages(DmaClient client, uint64_t address, size_t count, bool write,
                       std::vector<uint8_t *> &pages) {
  pages.clear();
  std::vector<Span> spans;
  if (!resolve(client, address, count, write, &spans, nullptr))
    return false;
  // Both translation sizes preserve the offset within each 4 KiB page.
  // Only the first span can start in the middle of one.
  for (const auto &span : spans) {
    size_t offset = address & PageMask;
    auto *base = span.ram - offset;
    for (size_t i = 0; i < span.size + offset; i += PageMask + 1)
      pages.push_back(base + i);
    address += span.size;
  }
  return true;
}

bool DmaBus::aliases_page(DmaClient client, uint32_t page, bool write,
                          const uint8_t *ram) {
  const size_t index = size_t(client);
  if ((page & PageMask) || index >= size_t(DmaClient::Count) ||
      (write && !routes[index].write_id))
    return false;
  uint64_t pa = page;
  size_t len = PageMask + 1;
  uint32_t attrs = 0;
  if (translated(client, write) &&
      !walk(regs.client_asid[index], page, write, pa, len, attrs))
    return false;
  auto w = physical(pa);
  return w.data == ram && w.size >= len;
}

bool DmaBus::read(DmaClient client, uint64_t address, void *dst, size_t count) {
  std::vector<Span> spans;
  if ((!dst && count) || !resolve(client, address, count, false, &spans, nullptr))
    return false;
  auto *out = static_cast<uint8_t *>(dst);
  for (const auto &span : spans) {
    std::memcpy(out, span.ram, span.size);
    out += span.size;
  }
  return true;
}

bool DmaBus::write(DmaClient client, uint64_t address, const void *src, size_t count) {
  return writev(client, {{address, src, count}});
}

bool DmaBus::writev(DmaClient client, const DmaWrite *writes, size_t count) {
  if (!writes && count)
    return false;
  // Save the resolved RAM spans. A transfer could itself change a page table
  // used by a later buffer, so a separate check followed by a re-walk is unsafe.
  std::vector<Span> spans;
  for (size_t i = 0; i < count; ++i) {
    const auto &w = writes[i];
    if ((!w.src && w.count) ||
        !resolve(client, w.address, w.count, true, &spans,
                 static_cast<const uint8_t *>(w.src)))
      return false;
  }
  for (const auto &span : spans) {
    std::memcpy(span.ram, span.src, span.size);
    if (writes_)
      writes_->host(span.ram, span.size);
  }
  return true;
}
