#include "block_image.h"
#include "../platform.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <utility>

namespace {
void put_le(uint8_t *dst, uint64_t value, unsigned bytes) {
  for (unsigned i = 0; i < bytes; ++i)
    dst[i] = uint8_t(value >> (8 * i));
}

// Standard CRC32 (poly 0xEDB88320), matching hekate's crc32_calc(0, ...) which
// the payload uses to validate the GPT. Init/final via ~ like the reference.
static uint32_t emu_crc32(const uint8_t *buf, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++)
      crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1)));
  }
  return ~crc;
}

// Minimal Switch GPT used only when there is no GPP dump. Leave LBA 0 blank.
static std::vector<uint8_t> synthetic_gpt() {
  std::vector<uint8_t> gpt(6 * 512);

  struct Part { const char *name; uint64_t first, last; };
  static const Part parts[] = {
      {"PRODINFO", 34, 8191},                 {"PRODINFOF", 8192, 16383},
      {"BCPKG2-1-Normal-Main", 16384, 32767}, {"BCPKG2-2-Normal-Sub", 32768, 49151},
      {"BCPKG2-3-SafeMode-Main", 49152, 65535},{"BCPKG2-4-SafeMode-Sub", 65536, 81919},
      {"BCPKG2-5-Repair-Main", 81920, 98303}, {"BCPKG2-6-Repair-Sub", 98304, 114687},
      {"SAFE", 114688, 245759},               {"SYSTEM", 245760, 5488639},
      {"USER", 5488640, 60014591},
  };
  const uint32_t nparts = sizeof(parts) / sizeof(parts[0]);

  uint8_t *entries = gpt.data() + 2 * 512; // LBA 2
  for (uint32_t i = 0; i < nparts; i++) {
    uint8_t *e = entries + i * 128;
    memset(e + 0x00, 0x11, 16);         // partition type GUID (non-zero => used)
    memset(e + 0x10, 0x20 + i, 16);     // unique partition GUID
    put_le(e + 0x20, parts[i].first, 8);
    put_le(e + 0x28, parts[i].last, 8);
    for (uint32_t c = 0; parts[i].name[c] && c < 36; c++) // name UTF-16LE
      put_le(e + 0x38 + c * 2, (uint16_t)parts[i].name[c], 2);
  }
  uint32_t ent_crc = emu_crc32(entries, nparts * 128);

  uint8_t *hdr = gpt.data() + 1 * 512; // LBA 1
  memcpy(hdr + 0x00, "EFI PART", 8);
  put_le(hdr + 0x08, 0x00010000, 4); // revision 1.0
  put_le(hdr + 0x0C, 0x5C, 4);       // header size 92
  put_le(hdr + 0x10, 0, 4);          // header CRC (filled after)
  put_le(hdr + 0x18, 1, 8);          // my LBA
  put_le(hdr + 0x20, 60030975, 8);   // alternate (backup) LBA
  put_le(hdr + 0x28, 34, 8);         // first usable LBA
  put_le(hdr + 0x30, 60014591, 8);   // last usable LBA
  memset(hdr + 0x38, 0xAB, 16);           // disk GUID
  put_le(hdr + 0x48, 2, 8);          // partition entry LBA
  put_le(hdr + 0x50, nparts, 4);     // number of entries
  put_le(hdr + 0x54, 128, 4);        // size of each entry
  put_le(hdr + 0x58, ent_crc, 4);    // entry-array CRC32
  put_le(hdr + 0x10, emu_crc32(hdr, 0x5C), 4); // header CRC32 (field zeroed)

  return gpt;
}

// A prefix names a consecutive .00 .. .99 dump. Check for holes even if
// a missing part would otherwise look like the end of the dump.
bool gpp_paths(const std::string &name, std::vector<std::string> &paths,
               std::string &error) {
  namespace fs = std::filesystem;
  std::error_code ec;
  bool single = fs::exists(name, ec);
  if (ec) {
    error = name + ": " + ec.message();
    return false;
  }
  for (unsigned i = 0; i <= 100; ++i) {
    std::string path = name + (i < 10 ? ".0" : ".") + std::to_string(i);
    if (!fs::exists(path, ec)) {
      if (!ec) continue;
      error = path + ": " + ec.message();
      return false;
    }
    if (single) {
      error = "ambiguous --rawnand: both " + name + " and " + path + " exist";
      return false;
    }
    if (i != paths.size() || i == 100) {
      error = "expected consecutive --rawnand parts from .00 to .99, found " + path;
      return false;
    }
    paths.push_back(path);
  }
  if (single) paths.push_back(name);
  if (paths.empty()) {
    error = "no --rawnand file or split dump found for " + name;
    return false;
  }
  return true;
}
} // namespace

void BlockImage::append(const std::shared_ptr<FILE> &file, uint64_t start,
                        uint64_t length) {
  if (parts_.empty()) size_ = 0;
  parts_.push_back({file, start, length});
  size_ += length;
}

// Transfer only bytes inside the partition. Advance by actual part sizes,
// keeping the underlying offset 64-bit on Windows as well as on Linux.
bool BlockImage::transfer(uint64_t offset, uint8_t *dst, const uint8_t *src,
                          size_t count) const {
  for (const Part &part : parts_) {
    if (offset >= part.length) {
      offset -= part.length;
      continue;
    }
    int fd = fileno(part.file.get());
    while (count && offset < part.length) {
      size_t n = std::min<uint64_t>(count, part.length - offset);
      ssize_t done = src ? pwrite(fd, src, n, part.start + offset)
                         : pread(fd, dst, n, part.start + offset);
      if (done < 0 && errno == EINTR) continue;
      if (done <= 0) return false;
      if (src) src += done;
      else dst += done;
      count -= done;
      offset += done;
    }
    if (!count) return true;
    offset = 0;
  }
  return !count;
}

bool BlockImage::read(uint64_t offset, void *buffer, size_t count) const {
  auto *dst = static_cast<uint8_t *>(buffer);
  if (!count) return true;
  size_t available = offset < size_ ? std::min<uint64_t>(count, size_ - offset) : 0;
  if (!backed() || available < count) {
    size_t from = backed() ? available : 0;
    memset(dst + from, 0, count - from);
  }
  if (!available) return true;
  if (backed()) {
    if (!transfer(offset, dst, nullptr, available)) return false;
  } else if (offset < synthetic_.size()) {
    memcpy(dst, synthetic_.data() + offset,
           std::min<uint64_t>(available, synthetic_.size() - offset));
  }
  if (dirty_.empty()) return true;
  while (available) {
    size_t within = offset % sector_size;
    size_t n = std::min(available, sector_size - within);
    auto it = dirty_.find(offset / sector_size);
    if (it != dirty_.end()) memcpy(dst, it->second.data() + within, n);
    offset += n;
    dst += n;
    available -= n;
  }
  return true;
}

bool BlockImage::write(uint64_t offset, const void *buffer, size_t count) {
  if (offset > size_ || count > size_ - offset) return false;
  auto *src = static_cast<const uint8_t *>(buffer);
  if (!overlay_) return !backed() || transfer(offset, nullptr, src, count);

  while (count) {
    uint64_t lba = offset / sector_size;
    size_t within = offset % sector_size;
    size_t n = std::min(count, sector_size - within);
    auto it = dirty_.find(lba);
    if (it == dirty_.end()) {
      // ADMA descriptors can split a sector at any byte. Seed the untouched
      // bytes once, then merge subsequent fragments into this same sector.
      std::array<uint8_t, sector_size> sector{};
      if (n != sector_size && !read(offset - within, sector.data(), sector_size))
        return false;
      it = dirty_.emplace(lba, sector).first;
    }
    memcpy(it->second.data() + within, src, n);
    offset += n;
    src += n;
    count -= n;
  }
  return true;
}

BlockImage *StorageImages::partition(uint32_t access) {
  switch (access) {
  case 0: return &gpp;
  case 1: return &boot0;
  case 2: return &boot1;
  default: return nullptr; // Unsupported partitions must never alias GPP.
  }
}

bool StorageImages::open(const StorageOptions &options, std::string &error) {
  error.clear();
  if (!options.emmc.empty() && (!options.boot0.empty() || !options.boot1.empty() ||
                                 !options.rawnand.empty())) {
    error = "--emmc cannot be combined with --boot0, --boot1 or --rawnand";
    return false;
  }

  StorageImages next;
  for (BlockImage *disk : {&next.sd, &next.boot0, &next.boot1, &next.gpp})
    disk->overlay_ = options.overlay;

  // Stage all handles before publishing any views. Combined partitions
  // share one handle and the last view closes it, including on errors.
  std::vector<std::string> mounted;
  auto mount = [&](const std::string &path, BlockImage *disk) {
    if (path.empty()) return true;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
      error = path + ": " + (ec ? ec.message() : "expected a regular image file");
      return false;
    }
    // Two supposedly independent images must not alias each other in
    // direct mode, even through symlinks or an auto-discovered sd.img.
    for (const auto &other : mounted) {
      if (std::filesystem::equivalent(path, other, ec) || ec) {
        error = path + " and " + other + ": " +
                (ec ? ec.message() : "cannot mount the same file twice");
        return false;
      }
    }
    mounted.push_back(path);
    FILE *handle = platform_fopen(path.c_str(), options.overlay ? "rb" : "r+b");
    if (!handle) {
      error = path + ": " + strerror(errno);
      if (!options.overlay) error += " (try --overlay for a read-only image)";
      return false;
    }
    std::shared_ptr<FILE> file(handle, fclose);
    int64_t bytes = file_size64(fileno(file.get()));
    if (bytes <= 0 || bytes % BlockImage::sector_size) {
      error = path + ": image must contain whole 512-byte sectors";
      return false;
    }
    uint64_t length = bytes;
    if (!disk) {
      if (length <= 2 * boot_size) {
        error = "--emmc needs 4 MiB BOOT0, 4 MiB BOOT1 and at least one GPP sector";
        return false;
      }
      next.boot0.append(file, 0, boot_size);
      next.boot1.append(file, boot_size, boot_size);
      next.gpp.append(file, 2 * boot_size, length - 2 * boot_size);
    } else {
      if ((disk == &next.boot0 || disk == &next.boot1) && length > boot_size) {
        error = path + ": BOOT image exceeds 4 MiB";
        return false;
      }
      disk->append(file, 0, length);
    }
    return true;
  };

  if (!mount(options.emmc, nullptr) || !mount(options.boot0, &next.boot0) ||
      !mount(options.boot1, &next.boot1) || !mount(options.sd, &next.sd))
    return false;
  if (!options.rawnand.empty()) {
    std::vector<std::string> paths;
    if (!gpp_paths(options.rawnand, paths, error)) return false;
    for (const auto &path : paths)
      if (!mount(path, &next.gpp)) return false;
  }
  if (next.gpp.size() / BlockImage::sector_size > UINT32_MAX) {
    error = "GPP exceeds the 32-bit EXT_CSD sector count";
    return false;
  }
  if (!next.gpp.backed()) next.gpp.synthetic_ = synthetic_gpt();
  *this = std::move(next);
  return true;
}
