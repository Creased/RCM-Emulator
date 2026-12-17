#pragma once

#include <algorithm>
#include <cstdint>
#include "gic.h"

// One controller's PIO engine. The device consumes a write only when the
// packet is complete. A repeated START preserves the slave register pointer.
// The 12-bit size field describes 1..4096 bytes, exposed eight words at a time.
class I2cPacket {
  enum { RxRequest = 1, TxRequest = 2, NoAck = 8, AllDone = 64,
         PacketDone = 128, ClearDone = 1 << 11 };
  enum Phase { Protocol, Length, Header, Payload } phase = Protocol;
  unsigned spi;
  uint32_t fifo = 0, mask = 0, latched = 0, clear = 0, xfer = 0;
  uint32_t pos = 0, rx_pos = 0, remaining = 0, id = 0, header = 0;
  bool draining = false;
  unsigned rx_words() const { return std::min(8u, (remaining + 3) / 4); }

  uint32_t status() const {
    uint32_t requests = 0;
    if (rx_words() > ((fifo >> 2) & 7))
      requests |= RxRequest;
    if (phase == Payload)
      requests |= TxRequest;
    return latched | requests;
  }
  void update() const { gic_set_spi(spi, (mask & status()) != 0); }

  void complete() {
    xfer = (1u << 24) | (id << 16) | ((size - 1) << 4);
    if (header & (1u << 17))
      latched |= PacketDone;
    if (!(header & ((1u << 16) | (1u << 15))))
      latched |= AllDone;
    draining = false;
  }

public:
  explicit I2cPacket(unsigned interrupt) : spi(interrupt) {}
  uint8_t tx[4096] = {}, rx[4096] = {};
  uint8_t slave = 0, reg = 0;
  uint32_t size = 0;
  bool reading = false;

  void reset() {
    *this = I2cPacket(spi);
    update();
  }

  // Returns true when a read header or a complete write is ready for the
  // slave. Linux supplies packet/controller IDs. BDK leaves those bits zero.
  bool push(uint32_t word) {
    switch (phase) {
    case Protocol:
      if ((word & 0xff) == 0x10) {
        id = (word >> 16) & 255;
        phase = Length;
        xfer = 0;
      }
      return false;
    case Length:
      size = (word & 0xfff) + 1;
      phase = Header;
      return false;
    case Header:
      header = word;
      slave = (word >> 1) & 127;
      reading = word & (1u << 19);
      pos = 0;
      if (!reading) {
        phase = Payload;
        update();
        return false;
      }
      break;
    case Payload:
      for (int i = 0; i < 4 && pos < size; ++i)
        tx[pos++] = uint8_t(word >> (8 * i));
      if (pos < size)
        return false;
      break;
    }
    phase = Protocol;
    return true;
  }

  void finish(bool ack) {
    rx_pos = 0;
    remaining = ack && reading ? size : 0;
    draining = remaining > 32;
    if (!ack) {
      latched |= NoAck;
      xfer = (id << 16) | 1u;
    } else if (!draining) {
      complete();
    }
    update();
  }

  uint32_t read(uint32_t off) {
    switch (off) {
    case 0x54: {
      uint32_t word = 0;
      for (int i = 0; i < 4 && remaining; ++i, --remaining)
        word |= uint32_t(rx[rx_pos++]) << (8 * i);
      if (draining && remaining <= 32)
        complete();
      update();
      return word;
    }
    case 0x58: return xfer;
    case 0x5c: return fifo;
    case 0x60: return 0x80 | rx_words(); // TX drains synchronously
    case 0x64: return mask;
    case 0x68: return status();
    case 0x70: return status() & mask;
    case 0x84: return clear & ~1u;
    case 0x88: return clear & 1;
    default: return 0;
    }
  }

  void write(uint32_t off, uint32_t value) {
    switch (off) {
    case 0x5c:
      fifo = value & ~3u; // FLUSH commands self-clear, triggers persist
      if (value & 1) {
        remaining = 0;
        draining = false;
      }
      if (value & 2)
        phase = Protocol;
      break;
    case 0x64: mask = value; break;
    case 0x68: latched &= ~value; break; // requests reflect live FIFO levels
    case 0x84:
      clear = value;
      if (value & 1)
        latched |= ClearDone;
      break;
    default: return;
    }
    update();
  }
};
