#include "i2c3.h"
#include "i2c_packet.h"
#include "trace.h"
#include "../emu_state.h"
#include "memory_map.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

// ============================================================================
//  I²C3 + STMFTS (FTS4) touchscreen
//
//  Reference:
//   - hekate/bdk/soc/i2c.c       — Tegra I²C controller register protocol
//   - hekate/bdk/input/touch.{c,h} — STMFTS / FTS4 wire protocol on I²C3@0x49
//   - switchroot L4T drivers/input/touchscreen/stm/ftm4_ts.c — tuning and event IRQ
//
//  Hekate uses two I²C transfer modes:
//   * Normal mode: writes/reads ≤8 bytes via CMD_DATA1/CMD_DATA2 with a single
//     CMD_ADDR0+CNFG round-trip. Used for short FTS4 commands.
//   * Packet mode: variable-length, FIFO-driven. A 3-word header is pushed to
//     TX_FIFO, then payload words. Combined write+read sequences use a
//     REP_START header followed by a READ header. Used for FTS4 register
//     reads (HW_REG_READ, FB_REG_READ) and event polling.
//
//  This stub captures TX bytes from both modes into `tx_buf`, runs an
//  `execute()` step that interprets the FTS4 command and produces RX bytes
//  in `rx_buf`, and serves those bytes back through CMD_DATA1/2 (normal) or
//  RX_FIFO (packet).
// ============================================================================

namespace {

// ---- FTS4 command opcodes (subset we need) ----
constexpr uint8_t  FTS4_CMD_READ_INFO            = 0x80;
constexpr uint8_t  FTS4_CMD_READ_STATUS          = 0x84;
constexpr uint8_t  FTS4_CMD_READ_ONE_EVENT       = 0x85;
constexpr uint8_t  FTS4_CMD_READ_ALL_EVENT       = 0x86;
constexpr uint8_t  FTS4_CMD_LATEST_EVENT         = 0x87;
constexpr uint8_t  FTS4_CMD_MS_MT_SENSE_OFF      = 0x92;
constexpr uint8_t  FTS4_CMD_MS_MT_SENSE_ON       = 0x93;
constexpr uint8_t  FTS4_CMD_SYSTEM_RESET         = 0xA0;
constexpr uint8_t  FTS4_CMD_CLEAR_EVENT_STACK    = 0xA1;
constexpr uint8_t  FTS4_CMD_MS_CX_TUNING         = 0xA3;
constexpr uint8_t  FTS4_CMD_SS_CX_TUNING         = 0xA4;
constexpr uint8_t  FTS4_CMD_READ_REG_EVENT       = 0xB2;
constexpr uint8_t  FTS4_CMD_HW_REG_READ          = 0xB6; // also HW_REG_WRITE
constexpr uint8_t  FTS4_CMD_SWITCH_SENSE_MODE    = 0xC3;
constexpr uint8_t  FTS4_CMD_VENDOR               = 0xCF;
constexpr uint8_t  FTS4_CMD_FB_REG_READ          = 0xD0; // also FB_REG_WRITE

constexpr uint8_t  FTS4_VENDOR_GPIO_STATE        = 0x01;

// ---- FTS4 HW register addresses (accessed via 0xB6) ----
constexpr uint16_t FTS4_HW_REG_CHIP_ID_INFO_ALT  = 0x0002; // returns chip_id at bytes [3..4]
constexpr uint16_t FTS4_HW_REG_CHIP_ID_INFO      = 0x0004; // returns chip_id at bytes [1..2]
constexpr uint16_t FTS4_HW_REG_EVENT_COUNT       = 0x0023;
constexpr uint16_t FTS4_HW_REG_SYS_RESET         = 0x0028;
constexpr uint16_t FTS4_HW_REG_INTERRUPT         = 0x002C;
constexpr uint8_t FTS4_INTERRUPT_ENABLE         = 1u << 6;
constexpr uint16_t FTS4_REG_CHANNEL_COUNTS       = 0x0014;

// ---- FTS4 chip identity ----
constexpr uint16_t FTS4_CHIP_ID                  = 0x3670;

// ---- FTS4 event opcodes (low nibble of event[0]) ----
constexpr uint8_t  FTS4_EV_NO_EVENT              = 0x00;
constexpr uint8_t  FTS4_EV_MULTI_TOUCH_ENTER     = 0x03;
constexpr uint8_t  FTS4_EV_MULTI_TOUCH_LEAVE     = 0x04;
constexpr uint8_t  FTS4_EV_MULTI_TOUCH_MOTION    = 0x05;
constexpr uint8_t  FTS4_EV_CONTROLLER_READY      = 0x10;
constexpr uint8_t  FTS4_EV_READ_REG_DONE         = 0x12;
constexpr uint8_t  FTS4_EV_STATUS                = 0x16;
constexpr uint8_t  FTS4_EV_VENDOR                = 0x20;

constexpr uint8_t FTS4_ADDR = 0x49;

// ---- I²C controller register offsets (within I2C3_BASE) ----
constexpr uint32_t I2C_CNFG                = 0x00;
constexpr uint32_t I2C_CMD_ADDR0           = 0x04;
constexpr uint32_t I2C_CMD_DATA1           = 0x0C;
constexpr uint32_t I2C_CMD_DATA2           = 0x10;
constexpr uint32_t I2C_STATUS              = 0x1C;
constexpr uint32_t I2C_TX_FIFO             = 0x50;
constexpr uint32_t CNFG_CMD1_READ          = 1u << 6;   // 0=write, 1=read
constexpr uint32_t CNFG_NORMAL_MODE_GO     = 1u << 9;
// Normal-mode register staging is independent of the packet parser.
uint8_t  slave_addr = 0;
uint32_t cmd_data[2] = {};
uint32_t last_cnfg = 0;
I2cPacket packet(92); // Tegra210 I2C3, GIC SPI 92
bool touch_irq_enabled = false;

// FTS4 command/response buffers
std::vector<uint8_t> tx_buf;     // accumulated TX bytes (cmd byte first)
std::vector<uint8_t> rx_buf;     // staged RX bytes

// FTS4 event stack (head = oldest event). Each entry is one 8-byte event.
using Event = std::array<uint8_t, 8>;
constexpr unsigned FTS4_FIFO_EVENTS = 32;
std::vector<Event> ev_stack;

// ---- Helpers ----

void enqueue_event(const Event &ev) {
  if (ev_stack.size() < FTS4_FIFO_EVENTS)
    ev_stack.push_back(ev);
}

void push_event(uint8_t op, uint8_t finger, uint16_t x, uint16_t y, uint16_t pressure) {
  Event ev = {};
  ev[0] = (uint8_t)((finger << 4) | (op & 0x0F));
  ev[1] = (uint8_t)((x >> 4) & 0xFF);
  ev[2] = (uint8_t)((y >> 4) & 0xFF);
  ev[3] = (uint8_t)(((x & 0xF) << 4) | (y & 0xF));
  ev[4] = (uint8_t)(pressure & 0xFF);
  ev[5] = (uint8_t)((pressure >> 8) & 0xFF);
  ev[6] = 0x40; // pressure modifier sentinel — touch.c uses 0x40 fallback
  ev[7] = 0x00;
  enqueue_event(ev);
}

void push_controller_ready() {
  enqueue_event({FTS4_EV_CONTROLLER_READY});
}

void reset_controller() {
  touch_irq_enabled = false;
  ev_stack.clear();
  push_controller_ready();
}

// Move whatever SDL has queued into the FTS4 event stack, oldest first.
void try_emit_pending_touch(EmuState *state) {
  EmuState::TouchEvent ev;
  while (ev_stack.size() < FTS4_FIFO_EVENTS && state->touch_take(&ev)) {
    // pressure: a small non-zero value keeps z below the 500-palm-reject
    // threshold in touch.c (z = (pressure_lo|pressure_hi<<8) << 6 / (mod+0x40)).
    uint16_t pressure = (ev.op == FTS4_EV_MULTI_TOUCH_LEAVE) ? 0 : 0x10;
    push_event(ev.op, state->tc_finger_id, ev.x, ev.y, pressure);
  }
}

// Pop oldest event into 8-byte buffer; on empty, return NO_EVENT.
void pop_event_to(uint8_t *buf) {
  if (ev_stack.empty()) {
    std::memset(buf, 0, 8);
    buf[0] = FTS4_EV_NO_EVENT;
    return;
  }
  std::memcpy(buf, ev_stack.front().data(), 8);
  ev_stack.erase(ev_stack.begin());
}

// Run the buffered TX as an FTS4 command; populate rx_buf for the read phase.
void execute(EmuState *state, uint32_t expected_rx_size) {
  rx_buf.clear();
  const bool dir_read = expected_rx_size != 0;
  if (tx_buf.empty()) {
    rx_buf.resize(expected_rx_size);
    return;
  }
  uint8_t cmd = tx_buf[0];

  switch (cmd) {
  case FTS4_CMD_HW_REG_READ: { // 0xB6 — also HW_REG_WRITE
    if (tx_buf.size() < 3) break;
    uint16_t reg = ((uint16_t)tx_buf[1] << 8) | tx_buf[2];
    if (dir_read) {
      // HW_REG_READ
      if (reg == FTS4_HW_REG_CHIP_ID_INFO) {
        // touch.c expects: chip_id = buf[1]<<8 | buf[2]; fw = buf[3]<<8 | buf[4]
        rx_buf = {0x00,
                  (uint8_t)(FTS4_CHIP_ID >> 8), (uint8_t)(FTS4_CHIP_ID & 0xFF),
                  0x00, 0x01,    // fw_ver = 0x0001
                  0x00, 0x01};   // config ID and version indicate firmware is present
      } else if (reg == FTS4_HW_REG_CHIP_ID_INFO_ALT) {
        // Anti-clone check: chip_id at bytes [3..4]
        rx_buf = {0x00, 0x00, 0x00,
                  (uint8_t)(FTS4_CHIP_ID >> 8), (uint8_t)(FTS4_CHIP_ID & 0xFF),
                  0x00, 0x00};
      } else if (reg == FTS4_HW_REG_EVENT_COUNT) {
        try_emit_pending_touch(state);
        // Hekate and L4T both read the count in bits 15:9.
        uint8_t cnt = (uint8_t)ev_stack.size();
        rx_buf = {0x00, (uint8_t)(cnt << 1)};
      }
    } else {
      // HW_REG_WRITE: tx_buf[1..2] = reg, tx_buf[3..] = value
      if (tx_buf.size() >= 4) {
        if (reg == FTS4_HW_REG_SYS_RESET && tx_buf[3] == 0x80)
          reset_controller();
        else if (reg == FTS4_HW_REG_INTERRUPT)
          touch_irq_enabled = (tx_buf[3] & FTS4_INTERRUPT_ENABLE) != 0;
      }
      // Other HW writes: ignored.
    }
    break;
  }
  case FTS4_CMD_FB_REG_READ: { // 0xD0
    if (!dir_read) break;
    // touch_get_fw_info() does two reads:
    //   1. cmd = {0xD0, 0x00, 0x60}; reads 3 bytes. Hekate then forms the
    //      next address as cmd[1] = buf[2]; cmd[2] = buf[1]; — i.e. the
    //      payload of the second read lives at offset (buf[2] << 8) | buf[1].
    //      We hand back {x, 0x70, 0x00} so the second read targets 0x0070.
    //   2. cmd = {0xD0, 0x00, 0x70}; reads 9 bytes. Hekate decodes it as
    //         fw_id   = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4]
    //         ftb_ver = (buf[6] <<  8) |  buf[5]
    //         fw_rev  = (buf[8] <<  8) |  buf[7]
    if (tx_buf.size() >= 3) {
      uint16_t fb_off = ((uint16_t)tx_buf[1] << 8) | tx_buf[2];
      if (fb_off == 0x0060) {
        rx_buf = {0x00, 0x70, 0x00};
        break;
      }
      if (fb_off == 0x0070) {
        uint32_t fw  = state->touch_fw_id.load();
        uint16_t ftb = state->touch_ftb_ver.load();
        uint16_t rev = state->touch_fw_rev.load();
        rx_buf = {
          0x00,
          (uint8_t)((fw >> 24) & 0xFF), (uint8_t)((fw >> 16) & 0xFF),
          (uint8_t)((fw >>  8) & 0xFF), (uint8_t)(fw & 0xFF),
          (uint8_t)(ftb & 0xFF),        (uint8_t)((ftb >> 8) & 0xFF),
          (uint8_t)(rev & 0xFF),        (uint8_t)((rev >> 8) & 0xFF),
        };
        break;
      }
    }
    break;
  }
  case FTS4_CMD_VENDOR: { // 0xCF
    if (dir_read) break;
    // touch_get_panel_vendor() sends one byte (FTS4_VENDOR_GPIO_STATE) and
    // waits for an FTS4_EV_VENDOR event whose status byte matches. The event
    // payload (tmp[2..]) carries gpio0/gpio1/gpio2, looked up against the
    // _panels[] table in Hekate's bdk/input/touch.c. We mirror that table.
    static constexpr uint8_t kPanelGpios[][3] = {
      {1, 1, 1}, // 0: NISSHA NFT-K12D
      {0, 1, 1}, // 1: GiS GGM6 B2X
      {0, 0, 0}, // 2: NISSHA NBF-K9A
      {1, 0, 0}, // 3: GiS 5.5"
      {0, 0, 1}, // 4: Samsung TSP
      {1, 0, 1}, // 5: GiS VA 6.2"  (Hekate stores idx=-1 for this row)
    };
    if (tx_buf.size() >= 2 && tx_buf[1] == FTS4_VENDOR_GPIO_STATE) {
      uint8_t idx = state->touch_panel_idx.load();
      if (idx >= sizeof(kPanelGpios) / sizeof(kPanelGpios[0])) idx = 0;
      enqueue_event({
        FTS4_EV_VENDOR, FTS4_VENDOR_GPIO_STATE,
        kPanelGpios[idx][0], kPanelGpios[idx][1], kPanelGpios[idx][2],
      });
    }
    break;
  }
  case FTS4_CMD_LATEST_EVENT:
  case FTS4_CMD_READ_ONE_EVENT:
  case FTS4_CMD_READ_ALL_EVENT: {
    // A repeated START selects the command first. Only the read consumes
    // events, whether the two phases arrive via CMD_DATA or TX_FIFO.
    if (!dir_read) break;
    try_emit_pending_touch(state);
    uint32_t count = cmd == FTS4_CMD_READ_ALL_EVENT
                         ? (expected_rx_size + 7) / 8 : 1;
    rx_buf.resize(count * 8);
    for (uint32_t i = 0; i < count; ++i)
      pop_event_to(rx_buf.data() + 8 * i);
    break;
  }
  case FTS4_CMD_SYSTEM_RESET:
    if (dir_read) break;
    reset_controller();
    break;
  case FTS4_CMD_CLEAR_EVENT_STACK:
    if (dir_read) break;
    ev_stack.clear();
    break;
  case FTS4_CMD_MS_CX_TUNING:
  case FTS4_CMD_SS_CX_TUNING:
    // There is no analog panel to tune. The completion carries status 0.
    if (!dir_read && tx_buf.size() == 1) {
      uint8_t kind = cmd == FTS4_CMD_MS_CX_TUNING ? 0x01 : 0x02;
      enqueue_event({FTS4_EV_STATUS, kind});
    }
    break;
  case FTS4_CMD_READ_REG_EVENT:
    // The indirect read completes through the event FIFO. L4T requests
    // the emulated panel's Sense/Force counts together and logs the result.
    if (!dir_read && tx_buf.size() == 4 && tx_buf[1] == (FTS4_REG_CHANNEL_COUNTS >> 8) &&
        tx_buf[2] == (FTS4_REG_CHANNEL_COUNTS & 0xFF) && tx_buf[3] == 2)
      enqueue_event({FTS4_EV_READ_REG_DONE, tx_buf[1], tx_buf[2], 16, 28});
    break;
  case FTS4_CMD_MS_MT_SENSE_ON:
  case FTS4_CMD_MS_MT_SENSE_OFF:
  case FTS4_CMD_SWITCH_SENSE_MODE:
  case FTS4_CMD_READ_INFO:
  case FTS4_CMD_READ_STATUS:
  default:
    // Unmodelled writes are ACKed silently; unmodelled reads return zeros.
    break;
  }

  // A short device reply must never expose the previous packet's tail.
  rx_buf.resize(expected_rx_size, 0);
  TRACE("[i2c3] EXEC slave=0x%02X dir=%c cmd=0x%02X tx=%zuB rx=%zuB stack=%zu\n",
         FTS4_ADDR, dir_read ? 'R' : 'W', cmd, tx_buf.size(), rx_buf.size(),
         ev_stack.size());
}

void normal_transfer(EmuState *state, uint32_t config) {
  if (slave_addr != FTS4_ADDR)
    return;
  unsigned size = ((config >> 1) & 7) + 1;
  if (config & CNFG_CMD1_READ) {
    execute(state, size);
    cmd_data[0] = cmd_data[1] = 0;
    for (unsigned i = 0; i < size; ++i)
      cmd_data[i / 4] |= uint32_t(rx_buf[i]) << (8 * (i % 4));
  } else {
    tx_buf.resize(size);
    for (unsigned i = 0; i < size; ++i)
      tx_buf[i] = uint8_t(cmd_data[i / 4] >> (8 * (i % 4)));
    execute(state, 0);
  }
}

} // namespace

bool i2c3_touch_irq(const EmuState *state) {
  // Host events stay in the producer queue until a device read moves them
  // into the FIFO. Either queue can hold the controller's IRQ pin low.
  return touch_irq_enabled &&
         (!ev_stack.empty() || state->tc_q_head.load() != state->tc_q_tail.load());
}

void i2c3_reset(EmuState *state) {
  slave_addr = 0;
  cmd_data[0] = cmd_data[1] = 0;
  last_cnfg = 0;
  packet.reset();
  touch_irq_enabled = false;
  tx_buf.clear();
  rx_buf.clear();
  ev_stack.clear();
  EmuState::TouchEvent ev;
  while (state->touch_take(&ev)) {
  }
  state->tc_pressed = false;
}

uint32_t i2c3_read(EmuState *, uint64_t addr) {
  uint32_t offset = uint32_t(addr - I2C3_BASE);
  switch (offset) {
  case I2C_CNFG:      return last_cnfg;
  case I2C_CMD_DATA1: return cmd_data[0];
  case I2C_CMD_DATA2: return cmd_data[1];
  case I2C_STATUS:    return slave_addr == FTS4_ADDR ? 0 : 1; // NOACK
  default:            return packet.read(offset);
  }
}

void i2c3_write(EmuState *state, uint64_t addr, uint32_t val) {
  uint32_t offset = uint32_t(addr - I2C3_BASE);
  switch (offset) {
  case I2C_CNFG:
    last_cnfg = val & ~CNFG_NORMAL_MODE_GO;
    if (val & CNFG_NORMAL_MODE_GO)
      normal_transfer(state, val);
    break;
  case I2C_CMD_ADDR0:
    slave_addr = (val >> 1) & 0x7F;
    break;
  case I2C_CMD_DATA1:
    cmd_data[0] = val;
    break;
  case I2C_CMD_DATA2:
    cmd_data[1] = val;
    break;
  case I2C_TX_FIFO:
    if (!packet.push(val))
      break;
    if (packet.slave == FTS4_ADDR) {
      if (packet.reading) {
        execute(state, packet.size);
        std::memcpy(packet.rx, rx_buf.data(), packet.size);
      } else {
        tx_buf.assign(packet.tx, packet.tx + packet.size);
        execute(state, 0);
      }
    }
    packet.finish(packet.slave == FTS4_ADDR);
    break;
  default:
    packet.write(offset, val);
    break;
  }
}
