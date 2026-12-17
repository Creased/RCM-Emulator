#pragma once

#include "bcm4356_wl.h"
#include <array>
#include <deque>
#include <optional>

class Bcm4356;
class DmaBus;

// Host interface published by the simulated CR4 on release from reset.
// Doorbells run synchronously on the emulation thread.
class Bcm4356Msgbuf {
public:
  void start(Bcm4356 &chip, DmaBus &bus);
  void stop();
  void doorbell();
  void power_mailbox();
  uint32_t status() const { return interrupts; }
  void acknowledge(uint32_t bits) { interrupts &= ~bits; }

private:
  using Bytes = Bcm4356Wl::Bytes;
  using Record = std::array<uint8_t, 32>;
  struct Ring {
    uint64_t base = 0;
    uint16_t count = 0, stride = 0;
  };
  struct Buffer {
    uint32_t id;
    uint16_t size;
    uint64_t address;
  };
  struct Response {
    Bcm4356Wl next;
    Bcm4356Wl::Reply reply;
    Record completion;
  };
  struct Batch;
  enum Index { SubmitWrite, SubmitRead, CompleteWrite, CompleteRead };
  enum CommonRing { Control, RxPost, ControlDone, TxDone, RxDone };
  static constexpr unsigned QueueCount = 42; // Control, RX post and 40 flows

  uint8_t *tcm = nullptr;
  DmaBus *dma = nullptr;
  uint32_t interrupts = 0;
  Bcm4356Wl wl;
  std::array<Ring, QueueCount> flows{};
  std::deque<Buffer> responses, event_buffers, receive;
  std::deque<Bytes> events;
  std::optional<Response> pending;

  Ring common(CommonRing id) const;
  bool index(Index which, unsigned slot, uint16_t &value) const;
  bool post(Batch &batch, CommonRing id, const Record &item,
            const Record *second = nullptr);
  bool commit(Batch &batch);
  bool finish_response(Batch &batch, Response &response, const Record *ack);
  bool flush();
  bool control(Batch &batch, const uint8_t *item, size_t size);
  bool transmit(Batch &batch, unsigned id, const uint8_t *item);
  void consume(unsigned id, Ring ring, unsigned &budget);
};
