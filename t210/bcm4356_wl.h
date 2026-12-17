#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

// Offline FullMAC command state. Run command() on a copy and commit it
// only after the transport has accepted the reply and all its events.
class Bcm4356Wl {
public:
  using Bytes = std::vector<uint8_t>;
  struct Reply {
    int32_t status = 0;
    Bytes data;
    std::vector<Bytes> events; // complete Ethernet frames in delivery order
  };

  Bcm4356Wl() { event_mask.fill(0xFF); }
  // out_max supplies the GET_BSS_INFO capacity field. The transport owns
  // output limits and receives the full reply for every command.
  Reply command(uint32_t cmd, const uint8_t *input, std::size_t size,
                std::size_t out_max = 0);
  bool linked() const { return associated; }
  // The transport can echo this complete Ethernet frame to its own RX ring.
  bool loopback(const uint8_t *frame, std::size_t size) const;

private:
  using Mac = std::array<uint8_t, 6>;
  bool associated = false;
  Mac mac{0x02, 0x43, 0x56, 0, 0, 2};
  std::array<uint8_t, 4> country{'X', 'Z'};
  std::array<uint8_t, 16> event_mask;

  void event(Reply &reply, uint32_t type, uint32_t status = 0,
             uint16_t flags = 0, const Mac *peer = nullptr,
             const Bytes &payload = {}) const;
  void join(Reply &reply, const uint8_t *input, std::size_t size);
  void iovar(Reply &reply, bool set, const uint8_t *input, std::size_t size);
};
