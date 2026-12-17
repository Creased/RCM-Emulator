// Guest tests cover UART and GPIO. Here the clock can stop one microsecond
// before each reply, including while another rail is being unplugged.
#include "t210/joycon_rail.h"

#include <cassert>
#include <cstdio>
#include <initializer_list>

using Bytes = std::initializer_list<uint8_t>;

static void send(JoyConRail &rail, uint64_t now, Bytes bytes) {
  for (uint8_t b : bytes)
    joycon_tx(rail, b, now);
}

static void expect_at(JoyConRail &rail, uint64_t due, size_t size, uint8_t cmd) {
  std::deque<uint8_t> rx;
  joycon_tick(rail, due - 1, rx);
  assert(rx.empty());
  joycon_tick(rail, due, rx);
  assert(rx.size() == size && rx[5] == cmd);
}

int main() {
  const Bytes hello = {0x19,1,3,7,0, 0xA5,2,1,0x7E,0,0,0};
  const Bytes poll = {0x19,1,3,8,0, 0x92,0,1,0,0,0x69,0x2D,0x1F};
  constexpr uint64_t t = 1ULL << 32;
  JoyConRail left(false), right(true);
  std::deque<uint8_t> rx;
  joycon_set_attached(left, true);
  joycon_set_attached(right, true);
  send(left, t, hello);
  send(right, t, hello);
  send(left, t, {0x19,1,3,7,0,0xA5});
  joycon_set_attached(left, false); // Cancel the reply and the partial frame.
  joycon_set_attached(left, true);
  send(left, t + 1, {2,1,0x7E,0,0,0});
  expect_at(right, t + 160, 12, 0xA5);
  joycon_tick(left, t + 200, rx);
  assert(rx.empty() && !left.link.ready);

  // Oversized, inconsistent and corrupt frames cannot block a valid command.
  send(right, t + 200, {0x19,1,3,0xFF,0xFF});
  send(right, t + 200, {0x19,1,3,56,0,0x91,1,0,0});
  send(right, t + 200, {0x19,1,3,7,0,0x91,1,0,0,0,0,0x25});
  send(right, t + 200, {0x19,1,3,15,0,0x91,0x20,8,0,0,0xBD,0xB1,
                        0xC0,0xC6,0x2D,0,0,0,0,0});
  send(right, t + 200, {0x19,1,3,7,0,0x91,0x10,0,0,0,0,0x3D});
  send(right, t + 200, poll);
  // 40 us turnaround plus 10 bits/byte. Baud ACK at 1 Mbaud, then 3 Mbaud.
  expect_at(right, t + 360, 12, 0x94);
  expect_at(right, t + 440, 12, 0x94);
  expect_at(right, t + 684, 61, 0x92);

  right.buttons = 8;
  right.x = 1300;
  right.battery = 2;
  send(right, t + 700, poll);
  joycon_reset(right);
  send(right, t + 701, poll);
  joycon_tick(right, t + 2000, rx);
  assert(rx.empty() && !right.link.ready && !right.link.connected);
  assert(right.link.baud == 1000000 && right.right && right.attached);
  assert(right.buttons == 8 && right.x == 1300 && right.battery == 2);
  std::puts("joycon transport: PASS");
}
