// Standalone BPMP interrupt tests. All timestamps are guest microseconds.
#include "t210/bpmp_events.h"

#include <cstdio>
#include <cstdlib>

namespace {
#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

constexpr uint32_t Virq = 0x04, Vfiq = 0x0C, Isr = 0x10, Fir = 0x14;
constexpr uint32_t Force = 0x18, Unforce = 0x1C;
constexpr uint32_t Ier = 0x30, Enable = 0x34, Disable = 0x38, Class = 0x3C;
constexpr uint32_t Tmr8 = 0x78, Tmr9 = 0x80, Pcr = 4;
constexpr uint32_t Run = 1u << 31, Periodic = 1u << 30, Ack = 1u << 30;
constexpr uint32_t Wdt0 = 0x100, Wdt1 = 0x120, Wdt4 = 0x180, Command = 8;
constexpr uint32_t Start = 1, WdtIrq = 1u << 12, SystemReset = 1u << 14;
constexpr uint32_t Period1 = 1u << 4;

void controller() {
  BpmpEvents ev;
  CHECK(ev.irq() == -1 && ev.deadline() == UINT64_MAX);
  constexpr uint32_t high = 1u << 31;
  ev.write_ictlr(0x500 + Force, high);
  CHECK(ev.read_ictlr(0x500 + Fir) == high && ev.irq() == -1);
  ev.write_ictlr(0x500 + Enable, high);
  CHECK(ev.irq() == 191);

  ev.write_ictlr(Force, 0x21);
  ev.write_ictlr(Ier, 0x20);
  CHECK(ev.irq() == 5);
  ev.write_ictlr(Enable, 1);
  CHECK(ev.read_ictlr(Ier) == 0x21 && ev.irq() == 0);
  ev.write_ictlr(Class, 1);
  CHECK(ev.read_ictlr(Virq) == 0x20 && ev.read_ictlr(Vfiq) == 1);
  CHECK(ev.irq() == 5);
  ev.write_ictlr(Disable, 0x20);
  CHECK(ev.read_ictlr(Fir) == 0x21 && ev.irq() == 191);
  ev.write_ictlr(0x500 + Unforce, high);
  CHECK(ev.irq() == -1 && ev.read_ictlr(Vfiq) == 1);
  ev.write_ictlr(Class, 0);
  CHECK(ev.irq() == 0);
  ev.write_ictlr(Unforce, 1);
  CHECK(ev.read_ictlr(Fir) == 0x20 && ev.irq() == -1);
}

void one_shot() {
  BpmpEvents ev;
  constexpr uint32_t bit = 1u << 26; // IRQ 154, TMR8
  constexpr uint64_t t = (1ULL << 32) - 5;
  ev.timer_write(Tmr8, Run | 9, t);
  CHECK(ev.tick(t + 9) == -1 && !ev.read_ictlr(0x400 + Isr));
  CHECK(ev.tick(t + 10) == -1 && ev.irq() == -1);
  CHECK(ev.read_ictlr(0x400 + Isr) == bit);
  CHECK(!(ev.timer_read(Tmr8, t + 10) & Run));
  ev.write_ictlr(0x400 + Enable, bit);
  CHECK(ev.irq() == 154);
  ev.write_ictlr(0x400 + Force, bit);
  ev.write_ictlr(0x400 + Unforce, bit);
  ev.timer_write(Tmr8 + Pcr, 0, t + 10);
  CHECK(ev.irq() == 154); // Only PCR W1C acknowledges the timer.
  ev.timer_write(Tmr8 + Pcr, Ack, t + 10);
  CHECK(ev.tick(t + 1000) == -1 && ev.irq() == -1);
  CHECK(ev.deadline() == UINT64_MAX);
}

void timer_routes() {
  // TMR1 starts at zero, TMR3 follows the usec registers, and TMR0 is last.
  constexpr struct { uint32_t ptv; int irq; } routes[] = {
      {0x00, 0}, {0x08, 1}, {0x50, 41}, {0x58, 42}, {0x60, 121},
      {0x68, 152}, {0x70, 153}, {0x78, 154}, {0x80, 155}, {0x88, 156}};
  BpmpEvents ev;
  for (auto route : routes) {
    ev.write_ictlr((route.irq / 32) * 0x100 + Enable, 1u << (route.irq % 32));
    ev.timer_write(route.ptv, Run | 3, 0);
    CHECK(ev.timer_read(route.ptv + Pcr, 2) == 1);
  }
  CHECK(ev.tick(4) == -1);
  for (auto route : routes) {
    CHECK(ev.irq() == route.irq);
    ev.timer_write(route.ptv + Pcr, Ack, 4);
  }
  CHECK(ev.irq() == -1 && ev.deadline() == UINT64_MAX);
}

void periodic() {
  BpmpEvents ev;
  ev.write_ictlr(0x400 + Enable, 1u << 26);
  ev.timer_write(Tmr8, Run | Periodic | 9, 3);
  CHECK(ev.deadline() == 13);
  // Skip more periods than fit in a 32-bit counter, stopping 7 us into one.
  constexpr uint64_t t = 3 + (1ULL << 32) * 10 + 7;
  CHECK(ev.tick(t) == -1 && ev.irq() == 154);
  ev.timer_write(Tmr8 + Pcr, Ack, t);
  CHECK(ev.irq() == -1 && ev.deadline() == t + 3);
  CHECK(ev.tick(t + 2) == -1 && ev.irq() == -1);
  CHECK(ev.tick(t + 3) == -1 && ev.irq() == 154);
  ev.timer_write(Tmr8 + Pcr, Ack, t + 3);
  CHECK(ev.deadline() == t + 13);
  ev.timer_write(Tmr8, 0, t + 3);
  CHECK(ev.deadline() == UINT64_MAX);
  CHECK(ev.tick(t + 100) == -1 && ev.irq() == -1);
}

void gpio() {
  BpmpEvents ev;
  constexpr uint32_t bit = 1u << 23; // IRQ 87, GPIO6
  constexpr uint32_t pin = 1u << 6, falling = pin << 8;
  constexpr uint32_t rising = falling | pin, either = falling | (pin << 16);
  ev.write_ictlr(0x200 + Enable, bit);
  ev.gpio_sample(false, true, falling);
  ev.gpio_sample(true, false, falling);
  ev.gpio_sample(true, true, falling); // Already held at enable.
  CHECK(!ev.gpio_pending() && ev.irq() == -1);
  ev.gpio_sample(false, true, falling);
  CHECK(!ev.gpio_pending());
  ev.gpio_sample(true, true, falling);
  CHECK(ev.gpio_pending() && ev.irq() == 87);
  ev.gpio_sample(true, true, falling, true);
  ev.gpio_sample(true, true, falling);
  CHECK(!ev.gpio_pending() && ev.irq() == -1);

  ev.gpio_sample(false, true, rising);
  ev.gpio_sample(true, true, rising);
  CHECK(ev.gpio_pending()); // Edge survives the opposite transition.
  ev.gpio_sample(true, true, either, true);
  ev.gpio_sample(false, true, either);
  CHECK(ev.gpio_pending());
  ev.gpio_sample(false, true, either, true);
  ev.gpio_sample(true, true, either);
  CHECK(ev.gpio_pending());

  ev.gpio_sample(true, true, 0, true); // Active low level reasserts on W1C.
  CHECK(ev.gpio_pending() && ev.irq() == 87);
  ev.write_ictlr(0x200 + Disable, bit);
  CHECK(ev.read_ictlr(0x200 + Isr) == bit && ev.irq() == -1);
  ev.gpio_sample(false, true, 0, true);
  CHECK(!ev.gpio_pending() && !ev.read_ictlr(0x200 + Isr));
}

void arm(BpmpEvents &ev, uint32_t base, uint32_t config) {
  ev.timer_write(base, config, 0);
  ev.timer_write(base + Command, Start, 0);
  CHECK(ev.timer_read(base, 0) == config);
}

void watchdog_irqs() {
  BpmpEvents ev;
  constexpr uint32_t shared = 1u << 27, avp = 1u << 28;
  ev.write_ictlr(0x300 + Enable, shared | avp);
  ev.timer_write(Tmr9, Run | Periodic | 9, 0);
  constexpr uint32_t config = 9 | Period1 | WdtIrq;
  arm(ev, Wdt0, config);
  arm(ev, Wdt1, config);
  arm(ev, Wdt4, config);
  CHECK(ev.deadline() == 10);
  CHECK(ev.tick(9) == -1 && ev.irq() == -1);
  CHECK(ev.tick(10) == -1 && ev.irq() == 123);
  CHECK(ev.read_ictlr(0x300 + Isr) == (shared | avp));
  ev.timer_write(Wdt0 + Command, Start, 10);
  CHECK(ev.irq() == 123); // WDT1 still drives the shared line.
  ev.timer_write(Wdt1 + Command, Start, 10);
  CHECK(ev.irq() == 124);
  CHECK(ev.tick(17) == -1);
  ev.timer_write(Wdt4 + Command, Start, 17);
  CHECK(ev.irq() == -1 && ev.deadline() == 20);
  CHECK(ev.tick(20) == -1 && ev.read_ictlr(0x300 + Isr) == (shared | avp));
}

void watchdog_expiry() {
  BpmpEvents ev;
  ev.timer_write(Tmr8, Run | Periodic | 9, 0);
  ev.timer_write(Tmr9, Run | Periodic | 4, 0);
  arm(ev, Wdt0, 8 | Period1 | SystemReset);
  arm(ev, Wdt4, 9 | Period1 | SystemReset);
  CHECK(ev.deadline() == 5);
  CHECK(ev.tick(100) == 4); // 20 us precedes 40 us despite index order.
  CHECK(ev.tick(200) == -1);

  ev.gpio_sample(true, true, 0);
  ev.write_ictlr(Force, 1);
  ev.write_ictlr(Enable, 1);
  CHECK(ev.gpio_pending() && ev.irq() == 0);
  ev = BpmpEvents{};
  CHECK(!ev.gpio_pending() && ev.irq() == -1 && ev.deadline() == UINT64_MAX);
  CHECK(!ev.read_ictlr(Fir) && !ev.read_ictlr(Ier));
  CHECK(!ev.timer_read(Tmr8, 0) && !ev.timer_read(Tmr9, 0));
  CHECK(!ev.timer_read(Wdt4, 0));
  CHECK(ev.tick(1000) == -1 && ev.irq() == -1);
}
} // namespace

int main() {
  controller();
  one_shot();
  timer_routes();
  periodic();
  gpio();
  watchdog_irqs();
  watchdog_expiry();
  std::puts("bpmp events: PASS");
}
