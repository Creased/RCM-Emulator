// Host-only WL wire-format and state tests. No PCIe endpoint or guest RAM.
#include "t210/bcm4356_wl.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
using Bytes = Bcm4356Wl::Bytes;
using Reply = Bcm4356Wl::Reply;
constexpr char Ssid[] = "RCM-Offline";
const Bytes Ap = {2, 0x43, 0x56, 0, 0, 1};
const Bytes Station = {2, 0x43, 0x56, 0, 0, 2};

#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
  std::exit(1); \
} } while (0)

Reply run(Bcm4356Wl &wl, uint32_t cmd, const Bytes &input = {}, int status = 0) {
  auto r = wl.command(cmd, input.data(), input.size());
  CHECK(r.status == status);
  if (status)
    CHECK(r.data.empty() && r.events.empty());
  return r;
}

Bytes iovar(const char *name, const Bytes &value = {}) {
  Bytes request(name, name + std::strlen(name) + 1);
  request.insert(request.end(), value.begin(), value.end());
  return request;
}

Bytes ssid() {
  Bytes b(36);
  b[0] = 11;
  std::copy_n(Ssid, 11, b.begin() + 4);
  return b;
}

// Check the complete vendor header, network byte order, and trailing pad.
Bytes event(const Reply &r, size_t index, uint8_t type, uint8_t status = 0,
            uint8_t flags = 0, const Bytes &peer = Bytes(6)) {
  CHECK(index < r.events.size());
  const auto &b = r.events[index];
  CHECK(b.size() >= 74 && b.size() <= 255);
  CHECK(std::equal(Station.begin(), Station.end(), b.begin()));
  CHECK(std::equal(Station.begin(), Station.end(), b.begin() + 6));
  const Bytes header = {
      0x88, 0x6C, 0x80, 1, 0, uint8_t(b.size() - 18), 0, 0, 0x10, 0x18,
      0, 1, 0, 2, 0, flags, 0, 0, 0, type, 0, 0, 0, status,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, uint8_t(b.size() - 74)};
  CHECK(std::equal(header.begin(), header.end(), b.begin() + 12));
  CHECK(std::equal(peer.begin(), peer.end(), b.begin() + 48));
  CHECK(!std::memcmp(b.data() + 54, "wlan0", 6));
  CHECK(b[b.size() - 2] == 0 && b.back() == 0);
  return Bytes(b.begin() + 72, b.end() - 2);
}

void malformed() {
  Bcm4356Wl wl;
  CHECK(wl.command(262, nullptr, 1).status == -2);
  run(wl, 262, {}, -2);
  run(wl, 262, {0}, -2);
  run(wl, 263, {'j', 'o', 'i', 'n'}, -2);
  run(wl, 262, iovar("per_chan_info", Bytes(3)), -2);
  run(wl, 263, iovar("country", Bytes(3)), -2);
  run(wl, 263, iovar("cur_etheraddr", Bytes(5)), -2);
  run(wl, 263, iovar("event_msgs", Bytes(15)), -2);
  run(wl, 263, iovar("escan", Bytes(7)), -2);
  run(wl, 263, iovar("escan", Bytes(8)), -2); // action 0
  run(wl, 262, iovar("unknown"), -23);
  run(wl, 263, iovar("unknown"), -23);
  run(wl, 0xFFFFFFFFu, {}, -23);
  for (size_t n = 0; n < 36; n++)
    run(wl, 26, Bytes(n), -2);
  auto invalid = ssid();
  invalid[0] = 33;
  run(wl, 263, iovar("join", invalid), -2);
  invalid[3] = 0x80;
  run(wl, 26, invalid, -2);
  CHECK(!wl.linked());
  CHECK(run(wl, 262, iovar("event_msgs")).data == Bytes(16, 0xFF));
  CHECK(run(wl, 262, iovar("cur_etheraddr")).data == Station);
}

void scans() {
  Bcm4356Wl wl;
  CHECK(run(wl, 0).data == Bytes({0x77, 0x6C, 0xE4, 0x14}));
  CHECK(run(wl, 1).data == Bytes({2, 0, 0, 0}));
  auto up = run(wl, 2);
  CHECK(up.events.size() == 1);
  CHECK(event(up, 0, 54, 0, 0, Station) == Bytes({0, 1, 0, 0, 0}));
  auto scan = run(wl, 50);
  CHECK(scan.events.size() == 1 && event(scan, 0, 26).empty());
  auto b = run(wl, 51).data;
  CHECK(b.size() == 176);
  const Bytes prefix = {176, 0, 0, 0, 109, 0, 0, 0, 1, 0, 0, 0,
                        109, 0, 0, 0, 164, 0, 0, 0};
  CHECK(std::equal(prefix.begin(), prefix.end(), b.begin()));
  const uint8_t *ap = b.data() + 12;
  CHECK(std::equal(Ap.begin(), Ap.end(), ap + 8));
  CHECK(ap[18] == 11 && !std::memcmp(ap + 19, Ssid, 11));
  CHECK(ap[72] == 6 && ap[73] == 0x10 && ap[88] == 6);
  CHECK(ap[78] == 0xD8 && ap[79] == 0xFF); // -40 dBm
  CHECK(ap[116] == 132 && ap[120] == 32);
  CHECK(ap[132] == 0 && ap[133] == 11 && !std::memcmp(ap + 134, Ssid, 11));

  // Enhanced scans carry the same BSS in one partial result, followed
  // by a synchronization record with no entries.
  auto escan = iovar("escan", {1, 0, 0, 0, 1, 0, 0xCD, 0xAB});
  auto enhanced = run(wl, 263, escan);
  CHECK(enhanced.events.size() == 2);
  b[8] = 0xCD;
  b[9] = 0xAB;
  b[10] = 1;
  CHECK(event(enhanced, 0, 69, 8) == b);
  b.resize(12);
  b[0] = 12;
  b[10] = 0;
  CHECK(event(enhanced, 1, 69) == b);
  CHECK(!wl.linked());
}

void connection() {
  Bcm4356Wl wl;
  Bytes frame(1515, 0xA5);
  CHECK(!wl.loopback(frame.data(), 64));
  run(wl, 23, {}, -17);
  run(wl, 136, {}, -17);
  auto wrong = ssid();
  wrong[4] ^= 1;
  auto missed = run(wl, 26, wrong);
  CHECK(missed.events.size() == 1 && event(missed, 0, 0, 3).empty());
  CHECK(!wl.linked());

  // A transport can abandon a staged command without changing live state.
  auto staged = wl;
  auto join = run(staged, 26, ssid());
  CHECK(!wl.linked() && staged.linked());
  CHECK(join.events.size() == 5);
  const uint8_t types[] = {3, 7, 1, 16, 0};
  for (size_t i = 0; i < 5; i++)
    CHECK(event(join, i, types[i], 0, types[i] == 16, Ap).empty());
  wl = staged;
  CHECK(run(wl, 23).data == Ap);
  CHECK(run(wl, 25).data == ssid());
  CHECK(run(wl, 127).data == Bytes({0xD8, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0}));
  auto info = wl.command(136, nullptr, 0, 512);
  CHECK(!info.status && info.data.size() == 168);
  CHECK(info.data[0] == 0 && info.data[1] == 2);
  auto results = run(wl, 51).data;
  CHECK(results.size() == 176);
  CHECK(std::equal(info.data.begin() + 4, info.data.end(), results.begin() + 12));

  CHECK(!wl.loopback(nullptr, 64));
  CHECK(!wl.loopback(frame.data(), 13));
  CHECK(wl.loopback(frame.data(), 14));
  CHECK(wl.loopback(frame.data(), 1514));
  CHECK(!wl.loopback(frame.data(), 1515));
  auto down = run(wl, 52);
  CHECK(!wl.linked() && !wl.loopback(frame.data(), 64));
  CHECK(down.events.size() == 2);
  CHECK(event(down, 0, 11, 0, 0, Ap).empty());
  CHECK(event(down, 1, 16, 0, 0, Ap).empty());
  CHECK(run(wl, 52).events.empty());
  CHECK(run(wl, 25).data == Bytes(36));
  CHECK(run(wl, 127).data == Bytes(10));

  // Enable only LINK. The event mask filters reports independently of
  // association state. WLC_DOWN must also stop packet delivery.
  Bytes mask(16);
  mask[2] = 1;
  run(wl, 263, iovar("event_msgs", mask));
  CHECK(run(wl, 262, iovar("event_msgs")).data == mask);
  CHECK(run(wl, 50).events.empty());
  auto retry = run(wl, 263, iovar("join", ssid()));
  CHECK(wl.linked() && retry.events.size() == 1);
  CHECK(event(retry, 0, 16, 0, 1, Ap).empty());
  run(wl, 263, iovar("event_msgs", Bytes(16)));
  CHECK(run(wl, 3).events.empty());
  CHECK(!wl.linked() && !wl.loopback(frame.data(), 64));
}
} // namespace

int main() {
  malformed();
  scans();
  connection();
  std::puts("wifi commands: PASS");
}
