#include "bcm4356_wl.h"

#include <algorithm>
#include <cstring>
#include <string_view>

namespace {
using Bytes = Bcm4356Wl::Bytes;
using std::size_t;

// Broadcom WL ioctls and event numbers. All scan/join results describe
// the same open, local-only BSS. There is no host radio or network backend.
enum Command : uint32_t {
  GetMagic = 0, GetVersion = 1, Up = 2, Down = 3,
  GetBssid = 23, GetSsid = 25, SetSsid = 26, GetChannel = 29,
  Scan = 50, ScanResults = 51, Disassociate = 52, GetRevInfo = 98,
  GetRssi = 127, GetBssInfo = 136, GetBandList = 140,
  GetValidChannels = 217, GetVar = 262, SetVar = 263
};
enum Event : uint32_t {
  SsidResult = 0, Joined = 1, Authenticated = 3, Associated = 7,
  Disassociated = 11, Link = 16, ScanComplete = 26, Interface = 54,
  EscanResult = 69
};
constexpr int32_t BadArg = -2, NotAssociated = -17, Unsupported = -23;
constexpr uint32_t NoNetworks = 3, Partial = 8;
constexpr std::string_view Ssid = "RCM-Offline";
constexpr std::array<uint8_t, 6> Bssid{0x02, 0x43, 0x56, 0, 0, 1};
constexpr uint8_t Channel = 6;
constexpr int Rssi = -40;
constexpr uint32_t BssVersion = 109;
constexpr uint8_t Channels[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
                                36, 40, 44, 48};

uint16_t chanspec(uint8_t channel) {
  return (channel <= 14 ? 0x1000 : 0xD000) | channel; // 20 MHz
}

uint16_t get16(const uint8_t *p) { return p[0] | (p[1] << 8); }
uint32_t get32(const uint8_t *p) {
  return get16(p) | (uint32_t(get16(p + 2)) << 16);
}
void le16(Bytes &b, size_t i, uint16_t n) {
  b[i] = uint8_t(n);
  b[i + 1] = uint8_t(n >> 8);
}
void le32(Bytes &b, size_t i, uint32_t n) {
  le16(b, i, uint16_t(n));
  le16(b, i + 2, uint16_t(n >> 16));
}
void be16(Bytes &b, size_t i, uint16_t n) {
  b[i] = uint8_t(n >> 8);
  b[i + 1] = uint8_t(n);
}
void be32(Bytes &b, size_t i, uint32_t n) {
  be16(b, i, uint16_t(n >> 16));
  be16(b, i + 2, uint16_t(n));
}
Bytes word(uint32_t n) {
  Bytes b(4);
  le32(b, 0, n);
  return b;
}

Bytes channel_list(bool specs) {
  Bytes b(4 + 4 * sizeof(Channels));
  le32(b, 0, sizeof(Channels));
  size_t offset = 4;
  for (auto channel : Channels) {
    le32(b, offset, specs ? chanspec(channel) : channel);
    offset += 4;
  }
  return b;
}

// wl_bss_info_t v109 followed by the beacon's information elements. The
// length includes the alignment padding, the IE byte count excludes it.
void append_bss(Bytes &out) {
  constexpr uint8_t rates[] = {0x82, 0x84, 0x8B, 0x96, 12, 18, 24, 36,
                               48, 72, 96, 108};
  constexpr size_t header = 132;
  const size_t base = out.size();
  out.resize(base + header);
  le32(out, base, BssVersion);
  std::copy(Bssid.begin(), Bssid.end(), out.begin() + base + 8);
  le16(out, base + 14, 100);    // beacon interval, TU
  le16(out, base + 16, 0x401);  // ESS, short slots
  out[base + 18] = Ssid.size();
  std::copy(Ssid.begin(), Ssid.end(), out.begin() + base + 19);
  le32(out, base + 52, sizeof(rates));
  std::copy_n(rates, sizeof(rates), out.begin() + base + 56);
  le16(out, base + 72, chanspec(Channel));
  out[base + 76] = 1; // DTIM period
  le16(out, base + 78, uint16_t(Rssi));
  out[base + 80] = uint8_t(-90);
  out[base + 88] = Channel;
  le16(out, base + 116, header);
  le16(out, base + 124, 50); // SNR

  auto ie = [&](uint8_t id, const auto *data, size_t n) {
    out.push_back(id);
    out.push_back(uint8_t(n));
    out.insert(out.end(), data, data + n);
  };
  ie(0, Ssid.data(), Ssid.size());
  ie(1, rates, 8);
  ie(3, &Channel, 1);
  ie(50, rates + 8, sizeof(rates) - 8);
  le32(out, base + 120, out.size() - base - header);
  while ((out.size() - base) % 4)
    out.push_back(0);
  le32(out, base + 4, out.size() - base);
}

// A legacy scan stores a 32-bit count. Enhanced scans split that word
// into a synchronization ID and a 16-bit count.
Bytes scan_result(bool enhanced = false, uint16_t sync = 0, bool last = false) {
  Bytes out(12);
  if (!last)
    append_bss(out);
  le32(out, 0, out.size());
  le32(out, 4, BssVersion);
  if (enhanced) {
    le16(out, 8, sync);
    le16(out, 10, last ? 0 : 1);
  } else {
    le32(out, 8, 1);
  }
  return out;
}
} // namespace

void Bcm4356Wl::event(Reply &reply, uint32_t type, uint32_t status,
                      uint16_t flags, const Mac *peer, const Bytes &payload) const {
  if (!(event_mask[type / 8] & (1u << (type % 8))))
    return;
  // The Ethernet, vendor and wl_event_msg_t headers are network-endian.
  // The payload is the original WL byte string, followed by two pad bytes.
  auto &b = reply.events.emplace_back(72 + payload.size() + 2);
  std::copy(mac.begin(), mac.end(), b.begin());
  std::copy(mac.begin(), mac.end(), b.begin() + 6);
  be16(b, 12, 0x886C);
  be16(b, 14, 0x8001);
  be16(b, 16, b.size() - 18);
  b[20] = 0x10; // Broadcom OUI 00:10:18
  b[21] = 0x18;
  be16(b, 22, 1);
  be16(b, 24, 2);
  be16(b, 26, flags);
  be32(b, 28, type);
  be32(b, 32, status);
  be32(b, 44, payload.size());
  if (peer)
    std::copy(peer->begin(), peer->end(), b.begin() + 48);
  std::copy_n("wlan0", 5, b.begin() + 54);
  std::copy(payload.begin(), payload.end(), b.begin() + 72);
}

void Bcm4356Wl::join(Reply &r, const uint8_t *p, size_t size) {
  // Both SET_SSID and the join iovar begin with a fixed wlc_ssid_t.
  if (size < 36 || get32(p) > 32) {
    r.status = BadArg;
    return;
  }
  if (get32(p) != Ssid.size() || std::memcmp(p + 4, Ssid.data(), Ssid.size())) {
    event(r, SsidResult, NoNetworks);
    return;
  }
  associated = true;
  for (auto type : {Authenticated, Associated, Joined, Link, SsidResult})
    event(r, type, 0, type == Link ? 1 : 0, &Bssid);
}

bool Bcm4356Wl::loopback(const uint8_t *frame, size_t size) const {
  return associated && frame && size >= 14 && size <= 14 + 1500;
}

void Bcm4356Wl::iovar(Reply &r, bool set, const uint8_t *input, size_t size) {
  const auto *end = size ? static_cast<const uint8_t *>(std::memchr(input, 0, size))
                         : nullptr;
  if (!end || end == input) {
    r.status = BadArg;
    return;
  }
  std::string_view name(reinterpret_cast<const char *>(input), end - input);
  const auto *value = end + 1;
  size_t len = size - name.size() - 1;

  if (name == "cur_etheraddr" || name == "event_msgs") {
    auto field = [&](auto &bytes) {
      if (!set)
        r.data.assign(bytes.begin(), bytes.end());
      else if (len < bytes.size())
        r.status = BadArg;
      else
        std::copy_n(value, bytes.size(), bytes.begin());
    };
    if (name == "cur_etheraddr")
      field(mac);
    else
      field(event_mask);
  } else if (name == "country") {
    if (!set) {
      r.data.resize(12); // abbreviation, revision and country code
      std::copy(country.begin(), country.end(), r.data.begin());
      std::copy(country.begin(), country.end(), r.data.begin() + 8);
    } else if (len < 4) {
      r.status = BadArg;
    } else {
      std::copy_n(value, 3, country.begin());
    }
  } else if (set && name == "join") {
    join(r, value, len);
  } else if (set && name == "escan") {
    if (len < 8 || get16(value + 4) != 1) {
      r.status = BadArg;
      return;
    }
    uint16_t sync = get16(value + 6);
    event(r, EscanResult, Partial, 0, nullptr, scan_result(true, sync));
    event(r, EscanResult, 0, 0, nullptr, scan_result(true, sync, true));
  } else if (set) {
    r.status = Unsupported;
  } else if (name == "ver") {
    constexpr char version[] = "wl0: BCM4356 offline model\n";
    r.data.assign(version, version + sizeof(version));
  } else if (name == "chanspec") {
    r.data = word(chanspec(Channel));
  } else if (name == "chanspecs") {
    r.data = channel_list(true);
  } else if (name == "per_chan_info") {
    if (len < 4)
      r.status = BadArg;
    else
      r.data = word(value[0] <= 14 ? 3 : 7); // HW/SW valid, 5 GHz
  } else if (name == "nmode" || name == "mimo_bw_cap") {
    r.data = word(1);
  } else {
    r.status = Unsupported;
  }
}

Bcm4356Wl::Reply Bcm4356Wl::command(uint32_t cmd, const uint8_t *input,
                                    size_t size, size_t out_max) {
  Reply r;
  if (size && !input) {
    r.status = BadArg;
    return r;
  }
  auto &out = r.data;
  switch (cmd) {
  case GetMagic:   out = word(0x14E46C77); break;
  case GetVersion: out = word(2); break;
  case Up:
    event(r, Interface, 0, 0, &mac, {0, 1, 0, 0, 0}); // IF_ADD, STA
    break;
  case Down:
  case Disassociate:
    if (associated) {
      associated = false;
      event(r, Disassociated, 0, 0, &Bssid);
      event(r, Link, 0, 0, &Bssid);
    }
    break;
  case GetBssid:
    if (associated)
      out.assign(Bssid.begin(), Bssid.end());
    else
      r.status = NotAssociated;
    break;
  case GetSsid:
    out.resize(36);
    if (associated) {
      le32(out, 0, Ssid.size());
      std::copy(Ssid.begin(), Ssid.end(), out.begin() + 4);
    }
    break;
  case SetSsid: join(r, input, size); break;
  case GetChannel:
    out.resize(12);
    le32(out, 0, Channel);
    le32(out, 4, Channel);
    break;
  case Scan: event(r, ScanComplete); break;
  case ScanResults: out = scan_result(); break;
  case GetRevInfo:
    out.resize(68);
    le32(out, 0, 0x14E4);
    le32(out, 4, 0x43EC);
    le32(out, 12, 2);    // chip revision
    le32(out, 16, 43);   // D11 core revision
    le32(out, 40, 1);    // PCI
    le32(out, 44, 0x4356);
    le32(out, 48, 11);   // AC PHY
    break;
  case GetRssi:
    out.resize(10);
    le32(out, 0, associated ? uint32_t(Rssi) : 0);
    break;
  case GetBssInfo:
    if (!associated) {
      r.status = NotAssociated;
      break;
    }
    out.resize(4);
    append_bss(out);
    le32(out, 0, out_max ? out_max : out.size());
    break;
  case GetBandList:
    out.resize(12);
    le32(out, 0, 2);
    le32(out, 4, 1); // 5 GHz
    le32(out, 8, 2); // 2.4 GHz
    break;
  case GetValidChannels: out = channel_list(false); break;
  case GetVar:
  case SetVar: iovar(r, cmd == SetVar, input, size); break;
  default: r.status = Unsupported; break;
  }
  return r;
}
