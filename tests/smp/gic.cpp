// GICv2 distributor and CPU interface tests. No guest or Unicorn required.
#include "t210/gic.h"

#include <cstdio>
#include <cstdlib>

namespace {
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

uint32_t claim() { return gic_cpu_read(0x0C, 4); }
void end(uint32_t token) { gic_cpu_write(0x10, 4, token); }
void sgi(uint32_t request) { gic_dist_write(0xF00, 4, request); }

void start() {
  gic_reset();
  CHECK(gic_dist_read(0x004, 4) == 0x467); // four interfaces, 256 IDs
  CHECK(gic_dist_read(0x800, 4) == 0x01010101);
  gic_dist_write(0, 4, 1);
  for (unsigned cpu = 0; cpu < GIC_NR_CPUS; ++cpu) {
    gic_select_cpu(cpu);
    CHECK(gic_dist_read(0, 4) == 1 && gic_cpu_read(0, 4) == 0);
    gic_dist_write(0x800, 4, ~0u); // private targets are read-only
    CHECK(gic_dist_read(0x800, 4) == (0x01010101u << cpu));
    CHECK(gic_dist_read(0x100, 4) == 0xFFFF);
    gic_cpu_write(4, 4, 0xFF);
    gic_cpu_write(0, 4, 1);
    CHECK(claim() == 1023);
  }
}

void private_timers() {
  start();
  constexpr int timer = GIC_PPI_VTIMER;
  gic_select_cpu(1);
  gic_dist_write(0x080, 4, 1u << timer);
  gic_dist_write(0x100, 4, 1u << timer);
  gic_dist_write(0x400 + timer, 1, 0x63);
  gic_set_ppi(timer, true);
  CHECK(gic_irq_pending() && claim() == timer && !gic_irq_pending());
  CHECK(gic_cpu_read(0x14, 4) == 0x60);

  gic_select_cpu(2);
  CHECK(!gic_dist_read(0x080, 4) && !gic_dist_read(0x300, 4));
  CHECK(!gic_dist_read(0x400 + timer, 1) && !gic_dist_read(0x200, 4));
  gic_set_ppi(timer, true);
  CHECK(!gic_irq_pending()); // CPU1 alone enabled this PPI
  gic_dist_write(0x100, 4, 1u << timer);
  CHECK(claim() == timer); // still active on CPU1
  gic_set_ppi(timer, false);
  end(timer);
  CHECK(!gic_irq_pending());

  gic_select_cpu(1);
  CHECK(gic_dist_read(0x300, 4) == (1u << timer));
  end(timer);
  CHECK(gic_irq_pending()); // CPU1's timer level is still high
  gic_cpu_write(4, 4, 0x60);
  CHECK(!gic_irq_pending() && claim() == 1023);
  gic_set_ppi(timer, false);
}

void messages() {
  start();
  gic_select_cpu(3);
  sgi((1u << 17) | 5); // CPU3 -> CPU1
  gic_select_cpu(0);
  sgi((1u << 17) | 5); // same ID, second sender
  CHECK(!gic_irq_pending());
  gic_select_cpu(1);
  CHECK(gic_dist_read(0xF15, 1) == 9 && gic_dist_read(0xF24, 4) == 0x900);
  CHECK(claim() == 5 && !gic_irq_pending());
  CHECK(gic_dist_read(0xF25, 1) == 8);
  end(5);
  CHECK(claim() == (3u << 10 | 5));
  end(3u << 10 | 5);
  CHECK(claim() == 1023);
  gic_dist_write(0xF24, 4, 0xF00);
  gic_dist_write(0xF15, 1, 0xD);
  CHECK(claim() == (1u << 10 | 5));
  end(1u << 10 | 5);

  sgi((1u << 24) | 7); // everyone except CPU1
  sgi((2u << 24) | 8); // only CPU1
  sgi((3u << 24) | 1); // reserved
  for (unsigned cpu = 0; cpu < GIC_NR_CPUS; ++cpu) {
    gic_select_cpu(cpu);
    uint32_t token = (1u << 10) | (cpu == 1 ? 8 : 7);
    CHECK(claim() == token);
    end(token);
    CHECK(!gic_irq_pending());
  }
}

void shared_lines() {
  start();
  constexpr unsigned id = 42, spi = id - 32;
  gic_select_cpu(0);
  gic_dist_write(0x104, 4, 1u << spi);
  gic_set_spi(spi, true);
  CHECK(gic_irq_pending());
  gic_dist_write(0x800 + id, 1, 0);
  CHECK(!gic_irq_pending() && gic_dist_read(0x204, 4) == (1u << spi));
  gic_dist_write(0x800 + id, 1, 0xF6);
  CHECK(gic_dist_read(0x800 + id, 1) == 6);
  gic_select_cpu(1);
  CHECK(gic_irq_pending());
  gic_select_cpu(2);
  CHECK(gic_irq_pending() && claim() == id);
  gic_select_cpu(1);
  end(id); // only CPU2 can complete this delivery
  CHECK(!gic_irq_pending() && claim() == 1023);
  CHECK(gic_dist_read(0x304, 4) == (1u << spi));
  gic_select_cpu(2);
  end(id);
  gic_select_cpu(1);
  CHECK(claim() == id);
  gic_set_spi(spi, false);
  end(id);
  CHECK(!gic_irq_pending());

  // Edge latch survives a pulse. A split EOIR drops priority only.
  gic_dist_write(0xC08, 4, 2u << (spi * 2));
  gic_cpu_write(0, 4, 0x201);
  gic_set_spi(spi, true);
  gic_set_spi(spi, false);
  CHECK(claim() == id);
  end(id);
  CHECK(gic_cpu_read(0x14, 4) == 0xFF);
  CHECK(gic_dist_read(0x304, 4) == (1u << spi));
  gic_cpu_write(0x1000, 4, id);
  CHECK(!gic_dist_read(0x304, 4) && !gic_irq_pending());
}

void reset_isolation() {
  start();
  gic_select_cpu(2);
  gic_dist_write(0x104, 4, 1);
  gic_dist_write(0x820, 1, 6);
  gic_set_spi(0, true);
  CHECK(claim() == 32);
  gic_set_ppi(GIC_PPI_PTIMER, true);
  sgi((1u << 17) | 1);
  gic_select_cpu(1);
  gic_reset_cpu(2);
  CHECK(gic_dist_read(0x800, 1) == 2 && gic_cpu_read(0, 4) == 1);
  CHECK(claim() == (2u << 10 | 1));
  end(2u << 10 | 1);
  CHECK(claim() == 32); // CPU2 released the shared device's asserted line
  gic_select_cpu(2);
  CHECK(!gic_cpu_read(0, 4) && !gic_dist_read(0x200, 4));
  CHECK(gic_dist_read(0x304, 4) == 1); // CPU1 still owns the SPI
  gic_reset();
  CHECK(!gic_dist_read(0, 4) && !gic_dist_read(0x204, 4));
  CHECK(!gic_dist_read(0x304, 4) && gic_dist_read(0x800, 1) == 1);
}
} // namespace

int main() {
  private_timers();
  messages();
  shared_lines();
  reset_isolation();
  std::puts("GICv2 SMP: PASS");
}
