#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

struct StorageOptions {
  std::string sd, emmc, boot0, boot1, rawnand;
  bool overlay = false;
};

// One byte-addressable medium or hardware partition. A range can be a
// slice of a combined image, a whole file, or several unequal dump parts.
class BlockImage {
public:
  static constexpr size_t sector_size = 512;
  explicit BlockImage(uint64_t capacity) : size_(capacity) {}
  uint64_t size() const { return size_; }
  bool backed() const { return !parts_.empty(); }
  size_t parts() const { return parts_.size(); }

  // Reads pad past the end with zeroes. Writes must fit in their entirety.
  bool read(uint64_t offset, void *dst, size_t count) const;
  bool write(uint64_t offset, const void *src, size_t count);

private:
  friend struct StorageImages;
  struct Part {
    std::shared_ptr<FILE> file;
    uint64_t start, length;
  };
  void append(const std::shared_ptr<FILE> &file, uint64_t start, uint64_t length);
  bool transfer(uint64_t offset, uint8_t *dst, const uint8_t *src, size_t count) const;

  uint64_t size_;
  std::vector<Part> parts_;
  std::vector<uint8_t> synthetic_;
  bool overlay_ = false;
  // Each image has its own LBA namespace, even when sharing a file.
  std::unordered_map<uint64_t, std::array<uint8_t, sector_size>> dirty_;
};

struct StorageImages {
  static constexpr uint64_t boot_size = 4ull << 20;
  BlockImage sd{32ull << 30}, boot0{boot_size}, boot1{boot_size}, gpp{32ull << 30};

  bool open(const StorageOptions &options, std::string &error);
  BlockImage *partition(uint32_t access);
  bool overlay() const { return sd.overlay_; }
};
