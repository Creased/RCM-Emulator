#include "dma_bus.h"
#include "memory_map.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {
// T210 memory controller client IDs also select the direction-specific
// MC_SMMU_TRANSLATION_ENABLE bit. Legacy USB2 stays on the physical AHB path.
struct Route {
  const char *name;
  uint32_t asid_offset;
  unsigned read_id, write_id;
};
constexpr Route routes[] = {
    {"USB2", 0, 29, 59}, {"XUSB", 0x28C, 76, 77},
    {"SDMMC1", 0xA94, 96, 100}, {"SDMMC4", 0xAA0, 99, 103},
    {"AFI", 0x238, 14, 49}};
static_assert(sizeof(routes) / sizeof(*routes) == size_t(DmaClient::Count));

constexpr uint32_t Read = 1u << 31, Write = 1u << 30, Nonsecure = 1u << 29;
constexpr uint32_t NextLevel = 1u << 28, Reserved = 0x0FC00000, Pfn = 0x003FFFFF;
constexpr uint64_t AddressLimit = 1ULL << 34;
constexpr uint32_t PageFault = 1u << 10, DecodeError = 1u << 6;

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
}

void DmaBus::reset() { regs = Registers{}; }

bool DmaBus::mc_read(uint32_t off, uint32_t &value) const {
  switch (off) {
  case 0x00: value = regs.status; break;
  case 0x04: value = regs.mask; break;
  case 0x08: value = regs.error; break;
  case 0x0C: value = regs.error_address; break;
  case 0x10: value = regs.config; break;
  case 0x1C: value = regs.asid; break;
  case 0x20: value = regs.ptb[regs.asid]; break;
  case 0x30: case 0x34: case 0x9B8: value = 0; break; // TLB/PTC flush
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
    break;
  case 0x04: regs.mask = value; break;
  case 0x08: case 0x0C: break; // read-only fault capture
  case 0x10: regs.config = value & 1; break;
  case 0x1C: regs.asid = value & 0x7F; break;
  case 0x20: regs.ptb[regs.asid] = value & (Read | Write | Nonsecure | Pfn); break;
  case 0x30: case 0x34: case 0x9B8: break; // uncached walks
  default:
    if (int bank = enable_bank(off); bank >= 0) {
      regs.translate[bank] = value;
      return true;
    }
    if (int slot = asid_slot(off); slot >= 0) {
      regs.client_asid[slot] = value & 0xFF7F7F7F;
      return true;
    }
    return false;
  }
  return true;
}

DmaBus::Window DmaBus::physical(uint64_t address) const {
  if (address < IRAM_BASE)
    return {};
  const bool high = address >= DRAM_BASE;
  const auto &window = high ? dram : iram;
  const uint64_t offset = address - (high ? DRAM_BASE : IRAM_BASE);
  if (!window.data || offset >= window.size)
    return {};
  return {window.data + offset, window.size - size_t(offset)};
}

// Page table fetches are physical. Neither a device mapping nor the CPU MMU
// can redirect them into a peripheral or the CPU's low scratch mapping.
bool DmaBus::table_entry(uint32_t table, unsigned index, uint32_t &entry) const {
  auto word = physical((uint64_t(table & Pfn) << 12) + 4 * index);
  if (word.size < sizeof(entry))
    return false;
  std::memcpy(&entry, word.data, sizeof(entry));
  return true;
}

bool DmaBus::walk(uint32_t asids, uint64_t iova, bool write, uint64_t &address,
                  size_t &length, uint32_t &attrs) const {
  // Each 4 GiB slice selects a separate 7-bit ASID within the client register.
  const unsigned asid = (asids >> (8 * (iova >> 32))) & 0x7F;
  const uint32_t root = regs.ptb[asid];
  const uint32_t required = Nonsecure | (write ? Write : Read);
  attrs = root & (Read | Write | Nonsecure);
  uint32_t entry;
  if ((attrs & required) != required ||
      !table_entry(root, (iova >> 22) & 1023, entry))
    return false;
  attrs &= entry;
  if ((entry & Reserved) || (attrs & required) != required)
    return false;
  uint64_t mask = (1ULL << 22) - 1;
  if (entry & NextLevel) {
    if (!table_entry(entry, (iova >> 12) & 1023, entry))
      return false;
    attrs &= entry;
    if ((entry & Reserved) || (attrs & required) != required)
      return false;
    mask = (1ULL << 12) - 1;
  }
  address = ((uint64_t(entry & Pfn) << 12) & ~mask) | (iova & mask);
  length = std::min(length, size_t(mask + 1 - (iova & mask)));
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
  return false;
}

bool DmaBus::resolve(DmaClient client, uint64_t address, size_t count, bool write,
                     std::vector<Span> *spans, const uint8_t *src) {
  const size_t index = size_t(client);
  if (index >= size_t(DmaClient::Count))
    return false;
  if (!count)
    return true;
  const Route &route = routes[index];
  const unsigned id = write ? route.write_id : route.read_id;
  const uint32_t asids = regs.client_asid[index];
  const bool translate = regs.config && route.asid_offset && (asids & (1u << 31)) &&
                         (regs.translate[id / 32] & (1u << (id % 32)));
  if (address >= AddressLimit || count > AddressLimit - address)
    return fault(client, address, write, translate, 0);

  while (count) {
    uint64_t pa = address;
    size_t length = count;
    uint32_t attrs = 0;
    if (translate && !walk(asids, address, write, pa, length, attrs))
      return fault(client, address, write, true, attrs);
    auto window = physical(pa);
    if (length > window.size)
      return fault(client, pa + window.size, write, false, 0);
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
  for (const auto &span : spans)
    std::memcpy(span.ram, span.src, span.size);
  return true;
}
