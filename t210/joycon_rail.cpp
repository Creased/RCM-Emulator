#include "joycon_rail.h"
#include "joycon_hid.h"

#include <algorithm>
#include <cstring>

namespace {

constexpr uint8_t Handshake = 0xA5, Command = 0x91, CommandReply = 0x94, Hid = 0x92;
constexpr uint8_t HostMagic[] = {0x19, 0x01, 0x03};
constexpr size_t Header = 12;

// The rail returns to the initial baud after two seconds without HID traffic.
void expire_session(JoyConRail &rail, uint64_t now) {
  if (rail.link.connected && now >= rail.link.last_hid_us + 2000000)
    joycon_reset(rail);
}

uint8_t crc8(const uint8_t *p, size_t count) {
  uint8_t crc = 0;
  while (count--) {
    crc ^= *p++;
    for (int bit = 0; bit < 8; ++bit)
      crc = uint8_t((crc << 1) ^ ((crc & 0x80) ? 0x8D : 0));
  }
  return crc;
}

uint32_t le32(const uint8_t *p) {
  return p[0] | (p[1] << 8) | (p[2] << 16) | (uint32_t(p[3]) << 24);
}

// Only factory stick data and case/button colours are populated. Erased
// user calibration makes the driver fall back to the factory calibration.
uint8_t spi_byte(bool right, uint32_t address) {
  constexpr uint8_t colours[][6] = {
      {0x00, 0xC3, 0xE3, 0x00, 0x1E, 0x1E},
      {0xFF, 0x45, 0x4E, 0x1E, 0x0A, 0x0A}};
  if (address >= 0x6050 && address < 0x6056)
    return colours[right][address - 0x6050];
  uint32_t offset = address - (right ? 0x6046 : 0x603D);
  if (offset < 9) {
    // Three pairs: max/centre/min on the left, centre/min/max on the right.
    bool centre = offset / 3 == (right ? 0u : 1u);
    uint16_t value = centre ? 0x800 : 0x500;
    uint8_t pair[3];
    joycon_pack_stick(pair, value, value);
    return pair[offset % 3];
  }
  return 0xFF;
}

// HID output 01 contains a packet number, eight rumble bytes, then the
// subcommand. A negative acknowledgement leaves bit 7 of byte 13 clear.
void subcommand(JoyConRail &rail, const uint8_t *in, size_t n, uint8_t *out) {
  out[14] = in[10];
  switch (in[10]) {
  case 0x02: // Device information, including a locally administered address.
    out[13] = 0x82;
    out[15] = 4;
    out[16] = 0x21;
    out[17] = rail.right ? 2 : 1;
    out[18] = 2;
    out[19] = 0x02;
    out[24] = out[17];
    out[25] = out[26] = 1;
    return;
  case 0x03: // Standard input mode.
    if (n < 12 || in[11] != 0x30) return;
    break;
  case 0x10: { // SPI read: echo the requested address and count.
    if (n < 16 || !in[15] || in[15] > JoyConRail::ReportSize - 20) return;
    uint32_t address = le32(in + 11);
    out[13] = 0x90;
    std::memcpy(out + 15, in + 11, 5);
    for (unsigned i = 0; i < in[15]; ++i)
      out[20 + i] = spi_byte(rail.right, address + i);
    return;
  }
  case 0x40: // Enable motion samples.
    if (n < 12) return;
    rail.link.imu = in[11] != 0;
    break;
  case 0x48: // Enable vibration. No physical actuator.
    if (n < 12) return;
    rail.link.rumble = in[11] != 0;
    break;
  case 0x51: // Charging configuration.
    if (n < 12) return;
    rail.link.charger = in[11];
    break;
  default:
    return;
  }
  out[13] = 0x80;
}

bool hid_report(JoyConRail &rail, uint64_t now, const uint8_t *in, size_t n, uint8_t *out) {
  if (!rail.link.connected || !n) return false;
  // A one-byte HID request polls the pad. Rumble-only packets need no reply.
  if (n != 1 && (n < 11 || in[0] != 0x01)) {
    if (n == 10 && in[0] == 0x10)
      rail.link.last_hid_us = now;
    return false;
  }
  rail.link.last_hid_us = now;
  out[0] = n == 1 ? 0x30 : 0x21;
  out[1] = uint8_t(now / 5000);
  if (n != 1) {
    subcommand(rail, in, n, out);
  } else if (rail.link.imu) {
    // Three stationary 5 ms samples, +1 g (4096) on Z, zero angular rate.
    for (unsigned i = 0; i < 3; ++i)
      out[13 + 12 * i + 5] = 0x10;
  }

  uint8_t level = std::min<uint8_t>(rail.battery, 4);
  bool charging = level < 4 && (rail.link.charger & 4);
  out[2] = uint8_t((level << 5) | (charging ? 0x10 : 0) | 1);
  uint32_t buttons = rail.buttons & (rail.right ? 0x0056FFu : 0xFF2900u);
  joycon_pack_buttons(out + 3, buttons);
  joycon_pack_stick(out + (rail.right ? 9 : 6), rail.x, rail.y);
  joycon_pack_stick(out + (rail.right ? 6 : 9), 2048, 2048);
  return true;
}

void handle_frame(JoyConRail &rail, uint64_t now) {
  auto &link = rail.link;
  const uint8_t *p = link.request.data();
  const uint8_t *in = p + Header;
  size_t n = p[3] - 7;
  JoyConRail::Reply reply;
  uint8_t *r = reply.bytes.data();
  uint8_t *out = r + Header;
  r[0] = 0x19;
  r[1] = 0x81;
  r[2] = 0x03;
  r[3] = 7;
  uint32_t baud = link.baud; // SET_BRATE is answered at the old rate.
  if (p[5] == Handshake) {
    // A5 carries a challenge in the header itself instead of a payload size.
    if (n || p[6] != 2 || p[7] != 1 || p[8] != 0x7E) return;
    joycon_reset(rail);
    link.ready = true;
    baud = link.baud;
    r[5] = Handshake;
    r[6] = r[7] = 2;
    r[8] = 0x7E;
  } else {
    // Hekate and hwtest omit the CRCs on some HID outputs.
    if (!link.ready || (p[10] && p[10] != crc8(in, n)) ||
        (p[11] && p[11] != crc8(p + 5, 6)))
      return;
    if (p[5] == Hid) {
      if (!hid_report(rail, now, in, n, out)) return;
      r[5] = Hid;
      r[7] = JoyConRail::ReportSize;
    } else if (p[5] == Command) {
      if (n && p[6] != 0x12 && p[6] != 0x20) return;
      r[5] = CommandReply;
      r[6] = p[6];
      switch (p[6]) {
      case 0x01: // Controller type and address, least significant byte first.
        r[7] = 12;
        out[0] = out[1] = rail.right ? 2 : 1;
        out[6] = 0x02;
        break;
      case 0x10:
        link.connected = true;
        link.last_hid_us = now;
        break;
      case 0x11:
        r[9] = link.connected ? 0 : 0x0F;
        link.connected = link.imu = link.rumble = false;
        break;
      case 0x12: {
        uint32_t rate = n == 4 ? le32(in) : 0;
        if (rate == 5 || rate == 10 || rate == 15)
          link.rate_ms = uint8_t(rate);
        else
          r[9] = 1;
        break;
      }
      case 0x13:
        r[7] = 4;
        out[0] = link.rate_ms;
        break;
      case 0x20: {
        uint32_t new_baud = n == 8 ? le32(in) : 0;
        if (new_baud == 1000000 || new_baud == 3000000)
          link.baud = new_baud;
        else
          r[9] = 1;
        break;
      }
      default:
        return;
      }
    } else {
      return;
    }
    r[3] += r[7];
    r[10] = crc8(out, r[7]);
    r[11] = crc8(r + 5, 6);
  }

  // A short turnaround and ten serial bits per byte. Deliver complete UART
  // frames in order, even when the guest writes several before polling.
  uint64_t start = link.pending.empty() ? now : std::max(now, link.pending.back().due_us);
  reply.due_us = start + 40 + ((5 + r[3]) * 10000000u + baud - 1) / baud;
  if (link.pending.size() < 8)
    link.pending.push_back(reply);
}

} // namespace

void joycon_reset(JoyConRail &rail) {
  rail.link = JoyConRail::Transport{};
}

void joycon_set_attached(JoyConRail &rail, bool attached) {
  if (rail.attached != attached) {
    joycon_reset(rail);
    rail.attached = attached;
  }
}

void joycon_tx(JoyConRail &rail, uint8_t byte, uint64_t now_us) {
  if (!rail.attached) return;
  expire_session(rail, now_us);
  auto &link = rail.link;
  if (now_us > link.last_byte_us + 2000)
    link.used = 0; // Drop a truncated frame after an idle gap.
  link.last_byte_us = now_us;
  // Ignore the A1..A4 wake burst and any debug UART traffic before the magic.
  if (link.used < sizeof(HostMagic) && byte != HostMagic[link.used])
    link.used = 0;
  if (!link.used && byte != HostMagic[0]) return;
  auto &p = link.request;
  p[link.used++] = byte;
  if (link.used < 5) return;
  // The LE16 length counts the seven command bytes and any payload.
  // Reject inconsistent lengths as soon as both have arrived, so a broken
  // request cannot consume the next one waiting for a nonexistent payload.
  if ((link.used == 5 && (p[4] || p[3] < 7 || 5u + p[3] > p.size())) ||
      (link.used == 9 && p[5] != Handshake && (p[8] || p[7] + 7 != p[3]))) {
    link.used = 0;
    return;
  }
  if (link.used == 5u + p[3]) {
    link.used = 0;
    handle_frame(rail, now_us);
  }
}

void joycon_tick(JoyConRail &rail, uint64_t now_us, std::deque<uint8_t> &rx) {
  if (!rail.attached) return;
  auto &pending = rail.link.pending;
  while (!pending.empty() && pending.front().due_us <= now_us) {
    const auto &p = pending.front().bytes;
    size_t count = 5u + p[3];
    if (rx.size() + count <= 512)
      rx.insert(rx.end(), p.begin(), p.begin() + count);
    pending.pop_front();
  }
  expire_session(rail, now_us);
}
