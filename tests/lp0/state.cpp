#include "t210/lp0.h"

#include <cstdio>
#include <cstdlib>

#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

int main() {
  Lp0State state;
  constexpr uint32_t power = 1u << 19;
  CHECK(!state.sleeping && !state.wake(true, power));
  CHECK(!state.enter(0, false) && !state.enter(2, false));
  CHECK(state.enter(1, true) && state.sleeping);
  CHECK(!state.enter(1, false)); // Duplicate DPD writes leave the latch alone.
  CHECK(!state.wake(true, power));
  CHECK(!state.wake(false, power));
  CHECK(!state.wake(true, ~power) && state.sleeping);
  CHECK(!state.wake(true, power)); // A masked edge was consumed.
  CHECK(!state.wake(false, power));
  CHECK(state.wake(true, power) && !state.sleeping);
  CHECK(!state.wake(true, power));
  CHECK(state.enter(3, true) && !state.wake(true, power));
  CHECK(!state.wake(false, power) && state.wake(true, power));
  CHECK(state.enter(1, false));
  state = Lp0State{};
  CHECK(!state.sleeping && !state.wake(true, power));

  CHECK(Lp0State::resume_error(2, IPL_LOAD_ADDR));
  CHECK(Lp0State::resume_error(1, 0));
  CHECK(Lp0State::resume_error(1, IRAM_BASE - 4));
  CHECK(!Lp0State::resume_error(1, IRAM_BASE));
  CHECK(!Lp0State::resume_error(1, IRAM_BASE + IRAM_SIZE - 4));
  CHECK(Lp0State::resume_error(1, IRAM_BASE + IRAM_SIZE));
  CHECK(Lp0State::resume_error(1, PMC_BASE));
  CHECK(!Lp0State::resume_error(0x80000001u, DRAM_BASE));
  CHECK(Lp0State::resume_error(1, DRAM_BASE + 2));
  CHECK(!Lp0State::resume_error(1, 0xFFFFFFFCu));
  CHECK(Lp0State::resume_error(1, 0xFFFFFFFFu));

  constexpr uint32_t cpu = 0x0001DE01u;
  CHECK(Lp0State::retained_gates(UINT32_MAX) == ~cpu);
  CHECK(Lp0State::retained_gates(0, UINT32_MAX) == cpu);
  CHECK(Lp0State::retained_gates(1u << 3, 1u << 15) == ((1u << 3) | (1u << 15)));
  std::puts("lp0 state: PASS");
}
