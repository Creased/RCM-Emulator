// Standalone host test. Run in an empty temporary working directory.
#include "t210/block_image.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

namespace {
constexpr size_t Sector = 512;
constexpr size_t Boot = 4 * 1024 * 1024;
constexpr uint64_t GiB = 1ULL << 30;

// Keep checks (including the I/O in their arguments) active under NDEBUG.
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

void save(const std::string &path, const std::string &data) {
  std::ofstream out(path, std::ios::binary);
  out.write(data.data(), data.size());
  out.close();
  CHECK(out);
}

void check_file(const std::string &path, const std::string &expected) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  CHECK(in.tellg() == std::streamoff(expected.size()));
  in.seekg(0);
  std::string actual(expected.size(), '?');
  CHECK(in.read(actual.data(), actual.size()));
  CHECK(actual == expected);
}

void open_images(StorageImages &images, const StorageOptions &options) {
  std::string error;
  if (!images.open(options, error)) {
    std::fprintf(stderr, "open: %s\n", error.c_str());
    std::exit(1);
  }
}

void expect(const BlockImage &image, uint64_t offset, const std::string &data) {
  std::string actual(data.size(), '?');
  CHECK(image.read(offset, actual.data(), actual.size()));
  CHECK(actual == data);
}

void defaults() {
  StorageImages images;
  open_images(images, {});
  CHECK(!images.sd.backed() && images.sd.size() == 32 * GiB);
  CHECK(!images.boot0.backed() && images.boot0.size() == Boot);
  CHECK(!images.boot1.backed() && images.boot1.size() == Boot);
  CHECK(!images.gpp.backed() && images.gpp.size() == 32 * GiB);
  expect(images.gpp, Sector, "EFI PART");
  CHECK(images.gpp.write(Sector + 4, "test", 4));
  expect(images.gpp, Sector, "EFI PART");
  StorageOptions options;
  options.overlay = true;
  open_images(images, options);
  CHECK(images.gpp.write(Sector + 4, "test", 4));
  expect(images.gpp, Sector, "EFI test");
  expect(images.boot1, Sector, std::string(8, '\0'));
  open_images(images, options);
  expect(images.gpp, Sector, "EFI PART");
}

void combined(bool overlay) {
  StorageOptions options;
  options.emmc = "unit-emmc.img";
  options.sd = "unit-card.img";
  options.overlay = overlay;
  const std::string base = std::string(Boot, '0') + std::string(Boot, '1') +
                           std::string(2 * Sector, 'G');
  const std::string card(2 * Sector, 'S');
  save(options.emmc, base);
  save(options.sd, card);
  std::string emmc = base, sd = card;
  {
    StorageImages images;
    open_images(images, options);
    BlockImage *views[] = {&images.boot0, &images.boot1, &images.gpp, &images.sd};
    for (unsigned i = 0; i < 4; ++i) {
      BlockImage &view = *views[i];
      size_t size = i < 2 ? Boot : 2 * Sector;
      CHECK(view.backed() && view.size() == size);
      char marker = "01GS"[i];
      expect(view, 0, std::string(8, marker));
      // Even if another partition follows, a short read is padded and
      // a crossing write must not land its first bytes in the current one.
      CHECK(!view.write(size - 3, "abcdef", 6));
      CHECK(!view.write(size, "x", 1));
      CHECK(!view.write(UINT64_MAX - 2, "abcd", 4));
      expect(view, size - 3, std::string(3, marker) + std::string(3, '\0'));
      expect(view, size + 8, std::string(3, '\0'));
      // Every view modifies the same LBA. The four overlays must not alias.
      char value = "abcd"[i];
      CHECK(view.write(13, &value, 1));
      if (i == 3) sd[13] = value;
      else emmc[i * Boot + 13] = value;
    }
    for (unsigned i = 0; i < 4; ++i)
      expect(*views[i], 0, i == 3 ? sd : emmc.substr(i * Boot, 2 * Sector));
  }
  check_file(options.emmc, overlay ? base : emmc);
  check_file(options.sd, overlay ? card : sd);
}

void split(bool overlay) {
  StorageOptions options;
  options.rawnand = "unit-split.bin";
  options.overlay = overlay;
  // The middle part is shorter than both neighbours. Dividing every
  // offset by the size of part 00 would send later writes to the wrong file.
  const std::string base = std::string(3 * Sector, 'A') + std::string(Sector, 'B') +
                           std::string(2 * Sector, 'C');
  save(options.rawnand + ".00", base.substr(0, 3 * Sector));
  save(options.rawnand + ".01", base.substr(3 * Sector, Sector));
  save(options.rawnand + ".02", base.substr(4 * Sector));
  std::string edited = base;
  {
    StorageImages images;
    open_images(images, options);
    BlockImage &disk = images.gpp;
    CHECK(disk.backed() && disk.size() == base.size());
    expect(disk, 0, base);
    auto patch = [&](size_t offset, const std::string &bytes) {
      CHECK(disk.write(offset, bytes.data(), bytes.size()));
      edited.replace(offset, bytes.size(), bytes);
      expect(disk, 0, edited);
    };
    patch(3 * Sector - 12, std::string(Sector + 27, 'x'));
    patch(3 * Sector - 4, "overlap");
    patch(4 * Sector - 3, "boundary");
    patch(4 * Sector + 1, "more");
    patch(edited.size() - 1, "Z");
    expect(disk, 3 * Sector - 5, edited.substr(3 * Sector - 5, Sector + 11));
    expect(disk, edited.size() - 1, std::string("Z\0\0", 3));
  }
  const std::string &saved = overlay ? base : edited;
  check_file(options.rawnand + ".00", saved.substr(0, 3 * Sector));
  check_file(options.rawnand + ".01", saved.substr(3 * Sector, Sector));
  check_file(options.rawnand + ".02", saved.substr(4 * Sector));
  StorageImages fresh;
  open_images(fresh, options);
  expect(fresh.gpp, 0, saved);
}

#ifdef __linux__
void sparse(bool overlay) {
  constexpr uint64_t high = 4 * GiB;
  StorageOptions options;
  options.rawnand = "unit-sparse.bin";
  options.overlay = overlay;
  // Seek across a hole. The entire test needs only two allocated disk blocks.
  std::ofstream out(options.rawnand, std::ios::binary);
  out.seekp(19).write("low", 3);
  out.seekp(high + 19).write("top", 3);
  out.seekp(high + Sector - 1).put('!');
  out.close();
  CHECK(out);
  {
    StorageImages images;
    open_images(images, options);
    CHECK(images.gpp.size() == high + Sector);
    expect(images.gpp, high + 19, "top");
    CHECK(images.gpp.write(high + 19, "new", 3));
    expect(images.gpp, high + 19, "new");
    expect(images.gpp, 19, "low");
    expect(images.gpp, high + Sector - 1, std::string("!\0", 2));
  }
  StorageImages fresh;
  open_images(fresh, options);
  expect(fresh.gpp, 19, "low");
  expect(fresh.gpp, high + 19, overlay ? "top" : "new");
}

// The Linux process is single-threaded. Probe a run of free descriptor
// numbers with a synthetic file, including the ones after the first slot.
std::array<int, 8> free_slots() {
  std::array<int, 8> slots{};
  std::array<FILE *, 8> files{};
  for (size_t i = 0; i < files.size(); ++i) {
    files[i] = std::fopen("unit-fd.img", "rb");
    CHECK(files[i]);
    slots[i] = fileno(files[i]);
  }
  for (FILE *file : files)
    CHECK(std::fclose(file) == 0);
  return slots;
}

void lifetimes() {
  StorageOptions options;
  options.sd = "unit-fd.img";
  options.rawnand = "unit-fd.bin";
  save(options.sd, std::string(Sector, 'S'));
  save(options.rawnand + ".00", std::string(Sector, 'A'));
  const auto before = free_slots();
  {
    StorageImages images;
    open_images(images, options);
    expect(images.gpp, 0, "A");
  }
  CHECK(before == free_slots());
  save(options.rawnand + ".01", std::string(Sector + 1, 'B'));
  {
    StorageImages images;
    std::string error;
    CHECK(!images.open(options, error) && !error.empty());
  }
  CHECK(before == free_slots());
}
#endif
} // namespace

int main() {
  defaults();
  for (bool overlay : {true, false}) {
    combined(overlay);
    split(overlay);
#ifdef __linux__
    sparse(overlay);
#endif
  }
#ifdef __linux__
  lifetimes();
#endif
  std::puts("block image test: PASS");
}
