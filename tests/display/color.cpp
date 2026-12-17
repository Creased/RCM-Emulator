// Host-only DC color checks. Register indices are DC word offsets.
#include "t210/dc_color.h"

#include <cstdio>
#include <cstdlib>

static void check(bool ok, const char *what, int line) {
  if (!ok) {
    std::fprintf(stderr, "DC color test failed at line %d: %s\n", line, what);
    std::exit(1);
  }
}
#define CHECK(expr) check((expr), #expr, __LINE__)

static uint32_t read(const DcColor &head, uint32_t index) {
  uint32_t value = 0;
  CHECK(head.read(index, value));
  return value;
}

int main() {
  DcColor a, b;
  constexpr uint32_t enabled = (1u << 20) | 8;
  CHECK(a.background() == 0xFF000000);
  CHECK(a.write(0x4E4, 0x77332211));
  CHECK(a.background() == 0xFF112233);
  CHECK(read(a, 0x4E4) == 0x77332211);
  uint32_t p = a.background();
  a.apply(&p, 1);
  CHECK(p == 0xFF112233);
  CHECK(!a.write(0x409, 0));
  CHECK(!a.read(0x409, p));

  // Identity CSC. Check both ends of the full-precision LUT2 region,
  // the first two compressed slots and the brightest possible input.
  a.write(0x32A, 256);
  a.write(0x32E, 256);
  a.write(0x332, 256);
  a.write(0x336, (511u << 16) | 1);
  a.write(0x336, (512u << 16) | 2);
  a.write(0x336, (519u << 16) | 3);
  a.write(0x336, (520u << 16) | 4);
  a.write(0x336, (4095u << 16) | 5);
  a.write(0x337, (0x10u << 16) | 0);
  a.write(0x337, (0x21u << 16) | 511);
  a.write(0x337, (0x32u << 16) | 512);
  a.write(0x337, (0x43u << 16) | 513);
  a.write(0x337, (0x54u << 16) | 959);
  a.write(0x430, enabled);
  CHECK(read(a, 0x430) == enabled);
  uint32_t frame[] = {0xFF010203, 0xFF040500};
  a.apply(frame, 2);
  CHECK(frame[0] == 0xFF213232);
  CHECK(frame[1] == 0xFF435410);

  // Change only the green input table and blue output table. The other
  // channels use the old mappings for the very same component value.
  uint64_t before = a.generation;
  a.write(0x333, 0x302);
  a.write(0x336, (520u << 16) | 1);
  a.write(0x337, (0xABu << 16) | 511);
  CHECK(a.generation != before);
  p = 0xFF010101;
  a.apply(&p, 1);
  CHECK(p == 0xFF2143AB);
  before = a.generation;
  CHECK(read(a, 0x336) == 1);
  CHECK(read(a, 0x337) == 511);
  a.write(0x338, (1u << 8) | 1);
  a.write(0x339, (511u << 8) | 1);
  CHECK(read(a, 0x336) == ((520u << 16) | 1));
  CHECK(read(a, 0x337) == ((0xABu << 16) | 511));
  a.write(0x339, (959u << 8) | 1);
  CHECK(read(a, 0x337) == ((0x54u << 16) | 511));
  CHECK(a.generation == before);
  a.write(0x430, 8);
  CHECK(a.generation != before);
  a.apply(&p, 1);
  CHECK(p == 0xFF2143AB);

  // Another head, with RGB mapped to G-R, (R+B)/2, R+B. Both odd
  // contributions to the average must be added before truncating.
  CHECK(b.generation == 0 && b.background() == 0xFF000000);
  for (uint32_t i = 0; i < 256; ++i) {
    b.write(0x336, (i << 16) | i);
    b.write(0x337, (i << 16) | i);
  }
  b.write(0x32A, 0xFFFFFF00);
  CHECK(read(b, 0x32A) == 0x300);
  b.write(0x32B, 256);
  b.write(0x32D, 128);
  b.write(0x32F, 128);
  b.write(0x330, 256);
  b.write(0x332, 256);
  b.write(0x430, enabled);
  frame[0] = 0xFF0F6411;
  frame[1] = 0xFF201303;
  b.apply(frame, 2);
  CHECK(frame[0] == 0xFF551020);
  CHECK(frame[1] == 0xFF001123);
  b.write(0x336, (4095u << 16) | 1);
  b.write(0x337, (0xAAu << 16) | 959);
  p = 0xFF010001;
  b.apply(&p, 1);
  CHECK(p == 0xFF00AAAA);

  b = DcColor{};
  CHECK(read(b, 0x430) == 0 && read(b, 0x32A) == 0);
  CHECK(a.background() == 0xFF112233);
  std::puts("DC color test: PASS");
}
