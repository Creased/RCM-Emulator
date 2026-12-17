// Scripted button input - see input_script.h.
//
// Syntax (identical for a file and for an inline spec; in a file one event per
// line, inline they're separated by ',' or ';'):
//
//     <when> <KEY> [hold_ms]
//
//   <when>    absolute time in ms ("3000"), or "+N" for N ms after the
//             previous event was released. Bare "+" means "+400".
//   <KEY>     POWER | PWR | P
//             VOL_DOWN | VOLDOWN | DOWN | D
//             VOL_UP   | VOLUP   | UP   | U
//   hold_ms   how long to hold the button, default 200 ms.
//
//     <when> TAP <x> <y> [hold_ms]
//
//   touches the screen at (x, y) in the 1280x720 landscape picture bdk's
//   touch driver reports (Nyx's coordinates), and lifts after hold_ms.
//
//     <when> USBSER <text>
//
//   types text into the USB serial port the PC has open (escapes as UART).
//
//     <when> USBSERFILE <file>
//
//   sends a file's raw contents through that port, as UARTFILE does on
//   UART-B.
//
//     <when> WAIT_UART <timeout_ms> <marker>
//   Pause the script clock until UART-B prints the marker or time runs out.
//
//     <when> JC L|R ATTACH|DETACH
//     <when> JC L|R <button> ON|OFF
//     <when> JC L|R STICK <x> <y>
//     <when> JC L|R BATTERY <0..4>
//   Rail events are instantaneous. Controls keep their value until changed.
//
//     <when> GAMECARD IN | OUT
//
//   puts a cartridge in the game card slot, or takes it out: the slot's
//   card-detect line (PS3) reads low while one is in. Nothing behind it is
//   emulated; it is the line alone.
//
//     <when> SNAP <file>
//
//   writes the next guest panel frame to <file>, raw like last_fb.rgba
//   (B, G, R, A bytes) with its size in the matching .meta. For screenshots
//   at a known point of a run: guest time runs faster than the wall clock,
//   so the once-a-second last_fb.rgba cannot be timed from outside.
//
// '#' starts a comment. Example - walk 6 entries down a menu and select:
//
//     rcm_emu payload.bin --input-script "3000 D, + D, + D, + D, + D, + D, + P"
//
// or the same thing in a file:
//
//     # pick the 7th menu entry
//     3000 VOL_DOWN
//     +    VOL_DOWN
//     ...
//     +    POWER

#include "input_script.h"
#include "emu_state.h"
#include "t210/joycon_hid.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

enum class Key { Power, VolUp, VolDown, Uart, UartFile, UsbSer, UsbSerFile, Tap, Snap,
                 GameCard, WaitUart, JoyCon };
enum class RailAction { Attach, Button, Stick, Battery };

struct Event {
  uint64_t at_us = 0;   // press time
  uint64_t until_us = 0; // release time
  Key key = Key::Power;
  bool pressed = false;
  bool released = false;
  bool matched = false;  // WAIT_UART marker seen during this boot
  std::string data;      // UART / UARTFILE payload, SNAP file
  uint16_t x = 0, y = 0; // TAP panel coordinates or JC stick / battery
  RailAction action = RailAction::Attach;
  bool right = false, on = false;
  uint32_t mask = 0;
};

std::vector<Event> g_events;
bool g_active = false;
size_t g_done = 0;
uint64_t g_pause_us = 0;

constexpr uint64_t kDefaultHoldMs = 200;
constexpr uint64_t kDefaultGapMs = 400;

const char *key_name(Key k) {
  switch (k) {
  case Key::Power: return "POWER";
  case Key::VolUp: return "VOL+";
  case Key::Uart: return "UART";
  case Key::UartFile: return "UARTFILE";
  case Key::UsbSer: return "USBSER";
  case Key::UsbSerFile: return "USBSERFILE";
  case Key::Tap: return "TAP";
  case Key::Snap: return "SNAP";
  case Key::GameCard: return "GAMECARD";
  case Key::WaitUart: return "WAIT_UART";
  case Key::JoyCon: return "JC";
  default: return "VOL-";
  }
}

bool parse_key(const std::string &tok, Key *out) {
  std::string s;
  for (char c : tok)
    s.push_back((char)toupper((unsigned char)c));
  if (s == "POWER" || s == "PWR" || s == "P") { *out = Key::Power; return true; }
  if (s == "VOL_DOWN" || s == "VOLDOWN" || s == "DOWN" || s == "D") {
    *out = Key::VolDown; return true;
  }
  if (s == "VOL_UP" || s == "VOLUP" || s == "UP" || s == "U") {
    *out = Key::VolUp; return true;
  }
  // Feed bytes into the UART_B receive FIFO rather than pressing a button.
  // UART pushes the rest of the line literally (with \n / \r escapes);
  // UARTFILE pushes a file's raw contents, for binary protocol work.
  if (s == "UART") { *out = Key::Uart; return true; }
  if (s == "UARTFILE") { *out = Key::UartFile; return true; }
  if (s == "USBSER") { *out = Key::UsbSer; return true; }
  if (s == "USBSERFILE") { *out = Key::UsbSerFile; return true; }
  if (s == "TAP" || s == "T") { *out = Key::Tap; return true; }
  if (s == "SNAP") { *out = Key::Snap; return true; }
  if (s == "GAMECARD" || s == "GC") { *out = Key::GameCard; return true; }
  if (s == "WAIT_UART") { *out = Key::WaitUart; return true; }
  if (s == "JC") { *out = Key::JoyCon; return true; }
  return false;
}

bool decimal(const std::string &s, unsigned limit, uint16_t &out) {
  if (s.empty() || s.find_first_not_of("0123456789") != std::string::npos)
    return false;
  unsigned long n = strtoul(s.c_str(), nullptr, 10);
  if (n > limit) return false;
  out = (uint16_t)n;
  return true;
}

bool parse_rail(std::vector<std::string> &tok, Event &ev) {
  if (tok.size() < 4) return false;
  for (size_t i = 2; i < tok.size(); ++i)
    for (char &c : tok[i]) c = (char)toupper((unsigned char)c);
  if (tok[2] != "L" && tok[2] != "R") return false;
  ev.right = tok[2] == "R";
  const auto &op = tok[3];
  if (op == "ATTACH" || op == "DETACH") {
    ev.on = op == "ATTACH";
    return tok.size() == 4;
  }
  if (op == "STICK") {
    ev.action = RailAction::Stick;
    return tok.size() == 6 && decimal(tok[4], 4095, ev.x) && decimal(tok[5], 4095, ev.y);
  }
  if (op == "BATTERY") {
    ev.action = RailAction::Battery;
    return tok.size() == 5 && decimal(tok[4], 4, ev.x);
  }
  if (tok.size() != 5 || (tok[4] != "ON" && tok[4] != "OFF")) return false;
  for (auto &button : joycon_buttons[ev.right]) {
    if (op == button.name) {
      ev.action = RailAction::Button;
      ev.mask = button.mask;
      ev.on = tok[4] == "ON";
      return true;
    }
  }
  return false;
}

void apply_rail(EmuState &state, const Event &ev) {
  auto &rail = state.joycons[ev.right];
  switch (ev.action) {
  case RailAction::Attach: state.set_joycon_attached(ev.right, ev.on); break;
  case RailAction::Button:
    if (ev.on) rail.buttons |= ev.mask;
    else rail.buttons &= ~ev.mask;
    break;
  case RailAction::Stick: rail.x = ev.x; rail.y = ev.y; break;
  case RailAction::Battery: rail.battery = (uint8_t)ev.x; break;
  }
  printf("[input-script] %s @%llu us (UART-%c %s)\n", ev.data.c_str(),
         (unsigned long long)state.emu_usec, ev.right ? 'B' : 'C',
         rail.attached ? "Joy-Con" : "console");
}

// Expand the small escape set we accept in a literal UART payload.
std::string unescape(const std::string &in) {
  std::string out;
  for (size_t i = 0; i < in.size(); i++) {
    if (in[i] == '\\' && i + 1 < in.size()) {
      char c = in[++i];
      if (c == 'n') { out.push_back('\n'); continue; }
      if (c == 'r') { out.push_back('\r'); continue; }
      if (c == 't') { out.push_back('\t'); continue; }
      if (c == '0') { out.push_back('\0'); continue; }
      out.push_back(c);
      continue;
    }
    out.push_back(in[i]);
  }
  return out;
}

// Split on newlines, ',' and ';'. Strip '#' comments.
std::vector<std::string> split_events(const std::string &text) {
  std::vector<std::string> out;
  std::string cur;
  bool in_comment = false;
  for (char c : text) {
    if (c == '#') in_comment = true;
    if (c == '\n') { in_comment = false; }
    if (in_comment) { if (c != '\n') continue; }
    if (c == '\n' || c == ',' || c == ';') {
      out.push_back(cur);
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  out.push_back(cur);
  return out;
}

bool parse_text(const std::string &text) {
  uint64_t prev_release_us = 0;
  int lineno = 0;
  for (const std::string &raw : split_events(text)) {
    lineno++;
    // Tokenize on whitespace.
    std::vector<std::string> tok;
    {
      std::string t;
      for (char c : raw) {
        if (isspace((unsigned char)c)) {
          if (!t.empty()) { tok.push_back(t); t.clear(); }
        } else {
          t.push_back(c);
        }
      }
      if (!t.empty()) tok.push_back(t);
    }
    if (tok.empty()) continue; // blank / comment-only

    if (tok.size() < 2) {
      fprintf(stderr, "[input-script] entry %d: expected '<when> <KEY> [hold_ms]', got '%s'\n",
              lineno, raw.c_str());
      return false;
    }

    Event ev;
    const std::string &when = tok[0];
    if (when[0] == '+') {
      uint64_t gap = (when.size() > 1) ? strtoull(when.c_str() + 1, nullptr, 10)
                                       : kDefaultGapMs;
      ev.at_us = prev_release_us + gap * 1000ULL;
    } else {
      if (!isdigit((unsigned char)when[0])) {
        fprintf(stderr, "[input-script] entry %d: bad time '%s'\n", lineno, when.c_str());
        return false;
      }
      ev.at_us = strtoull(when.c_str(), nullptr, 10) * 1000ULL;
    }

    if (!parse_key(tok[1], &ev.key)) {
      fprintf(stderr, "[input-script] entry %d: unknown key '%s'\n", lineno, tok[1].c_str());
      return false;
    }

    if (ev.key == Key::JoyCon || ev.key == Key::WaitUart) {
      if (ev.key == Key::JoyCon) {
        if (!parse_rail(tok, ev)) {
          fprintf(stderr, "[input-script] entry %d: invalid Joy-Con event '%s'\n", lineno, raw.c_str());
          return false;
        }
        ev.data = raw.substr(raw.find(tok[1]));
      } else {
        uint16_t timeout;
        if (tok.size() < 4 || !decimal(tok[2], 65535, timeout) || !timeout) {
          fprintf(stderr, "[input-script] entry %d: expected WAIT_UART <1..65535 ms> <marker>\n", lineno);
          return false;
        }
        ev.until_us = ev.at_us + timeout * 1000ULL;
        size_t pos = raw.find(tok[2], raw.find(tok[1]) + tok[1].size()) + tok[2].size();
        ev.data = raw.substr(raw.find_first_not_of(" \t", pos));
        ev.data.erase(ev.data.find_last_not_of(" \t\r") + 1);
      }
      prev_release_us = ev.at_us;
      g_events.push_back(ev);
      continue;
    }

    if (ev.key == Key::Uart || ev.key == Key::UartFile || ev.key == Key::UsbSer ||
        ev.key == Key::UsbSerFile || ev.key == Key::Snap || ev.key == Key::GameCard) {
      // Everything after the keyword is the payload; keep interior spacing.
      size_t kpos = raw.find(tok[1]);
      std::string rest = (kpos == std::string::npos)
                             ? std::string()
                             : raw.substr(kpos + tok[1].size());
      size_t b = rest.find_first_not_of(" \t");
      rest = (b == std::string::npos) ? std::string() : rest.substr(b);
      while (!rest.empty() && (rest.back() == ' ' || rest.back() == '\t' ||
                               rest.back() == '\r'))
        rest.pop_back();
      ev.data = (ev.key == Key::Uart || ev.key == Key::UsbSer) ? unescape(rest) : rest;
      ev.until_us = ev.at_us;   // instantaneous, nothing to release
      prev_release_us = ev.at_us;
      g_events.push_back(ev);
      continue;
    }

    size_t hold_tok = 2;
    if (ev.key == Key::Tap) {
      if (tok.size() < 4) {
        fprintf(stderr, "[input-script] entry %d: expected '<when> TAP <x> <y> [hold_ms]'\n",
                lineno);
        return false;
      }
      // bdk's touch.c clamps raw samples to 15..1264 and 15..704 and
      // stretches that span over 1280x720; invert it.
      uint32_t x = std::min<uint32_t>(strtoul(tok[2].c_str(), nullptr, 10), 1279);
      uint32_t y = std::min<uint32_t>(strtoul(tok[3].c_str(), nullptr, 10), 719);
      ev.x = (uint16_t)(15 + (x * (1264 - 15) + 1279) / 1280);
      ev.y = (uint16_t)(15 + (y * (704 - 15) + 719) / 720);
      hold_tok = 4;
    }
    uint64_t hold_ms = (tok.size() > hold_tok)
                           ? strtoull(tok[hold_tok].c_str(), nullptr, 10)
                           : kDefaultHoldMs;
    if (hold_ms == 0) hold_ms = kDefaultHoldMs;
    ev.until_us = ev.at_us + hold_ms * 1000ULL;
    prev_release_us = ev.until_us;
    g_events.push_back(ev);
  }
  return !g_events.empty();
}

} // namespace

bool input_script_load(const char *spec) {
  if (!spec || !*spec) return false;
  g_events.clear();
  g_done = 0;
  g_pause_us = 0;

  std::string text;
  if (FILE *f = fopen(spec, "rb")) {
    char buf[4096];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
      text.append(buf, n);
    fclose(f);
    printf("[input-script] loaded from file: %s\n", spec);
  } else {
    text = spec; // treat as an inline spec
    printf("[input-script] inline spec: %s\n", spec);
  }

  if (!parse_text(text)) {
    fprintf(stderr, "[input-script] no usable events; script disabled\n");
    g_events.clear();
    return false;
  }

  g_active = true;
  printf("[input-script] %zu event(s) queued\n", g_events.size());
  return true;
}

bool input_script_active() { return g_active; }

uint64_t input_script_deadline() {
  if (!g_active) return UINT64_MAX;
  uint64_t next = UINT64_MAX;
  for (size_t i = g_done; i < g_events.size(); ++i) {
    const Event &ev = g_events[i];
    if (ev.released) continue;
    bool waiting = ev.key == Key::WaitUart && !ev.matched;
    uint64_t due = ev.pressed || waiting ? ev.until_us : ev.at_us;
    next = std::min(next, due + g_pause_us);
    if (!ev.pressed) break;
  }
  return next;
}

// Check each newly appended character, so a marker survives log trimming
// and a reboot cannot satisfy a wait with text from the previous boot.
void input_script_uart_b(const EmuState &state) {
  if (g_done >= g_events.size()) return;
  Event &ev = g_events[g_done];
  if (ev.key != Key::WaitUart || ev.matched ||
      state.emu_usec < ev.at_us + g_pause_us || state.emu_usec > ev.until_us + g_pause_us)
    return;
  const auto &log = state.uart_tx_log[1];
  size_t n = ev.data.size();
  if (log.size() >= n && log.compare(log.size() - n, n, ev.data) == 0)
    ev.matched = true;
}

void input_script_tick(EmuState &state) {
  if (!g_active || g_done >= g_events.size()) return;

  for (size_t i = g_done; i < g_events.size(); i++) {
    // Deadlines use the script clock. Logs always use the guest clock.
    uint64_t now = state.emu_usec - g_pause_us;
    Event &ev = g_events[i];
    // Events are ordered by press time; stop at the first future one.
    if (!ev.pressed && now < ev.at_us) break;

    if (ev.key == Key::WaitUart || ev.key == Key::JoyCon) {
      if (ev.key == Key::WaitUart) {
        if (!ev.matched && now < ev.until_us) break;
        g_pause_us += std::min(now, ev.until_us) - ev.at_us;
        printf("[input-script] WAIT_UART %s @%llu us\n",
               ev.matched ? "matched" : "timeout", (unsigned long long)state.emu_usec);
      } else {
        apply_rail(state, ev);
      }
      if (++g_done == g_events.size()) printf("[input-script] sequence complete\n");
      fflush(stdout);
      continue;
    }

    // GAMECARD is one-shot: the card-detect line follows at once.
    if (ev.key == Key::GameCard) {
      if (now < ev.at_us)
        break;
      bool in = ev.data != "OUT" && ev.data != "out" && ev.data != "0";
      state.gc_inserted.store(in);
      ev.pressed = ev.released = true;
      printf("[input-script] GAMECARD %s @%llu us (%zu/%zu)\n", in ? "IN" : "OUT",
             (unsigned long long)state.emu_usec, i + 1, g_events.size());
      fflush(stdout);
      if (i == g_done) {
        g_done++;
        if (g_done == g_events.size())
          printf("[input-script] sequence complete\n");
      }
      continue;
    }

    // Each SNAP consumes a separate guest panel frame, even in one batch.
    if (ev.key == Key::Snap) {
      if (now < ev.at_us)
        break;
      state.snap_request(ev.data);
      ev.pressed = ev.released = true;
      printf("[input-script] SNAP %s @%llu us (%zu/%zu)\n", ev.data.c_str(),
             (unsigned long long)state.emu_usec, i + 1, g_events.size());
      fflush(stdout);
      if (i == g_done) {
        g_done++;
        if (g_done == g_events.size())
          printf("[input-script] sequence complete\n");
      }
      continue;
    }

    // UART events are one-shot: push the bytes into UART_B's receive FIFO
    // (index 1 = UART_B, the port payloads use for their debug console) and
    // retire the event immediately.
    if (ev.key == Key::UsbSer || ev.key == Key::UsbSerFile) {
      if (now >= ev.at_us && !ev.pressed) {
        std::string bytes = ev.data;
        if (ev.key == Key::UsbSerFile) {
          // A file's raw contents, for sending a file to the payload.
          bytes.clear();
          if (FILE *f = fopen(ev.data.c_str(), "rb")) {
            char buf[4096];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
              bytes.append(buf, n);
            fclose(f);
          } else {
            fprintf(stderr, "[input-script] cannot open USBSERFILE '%s'\n",
                    ev.data.c_str());
          }
        }
        for (unsigned char ch : bytes)
          state.usb_serial_rx.push_back(ch);
        ev.pressed = ev.released = true;
        printf("[input-script] USB serial <- %zu byte(s) @%llu us (%zu/%zu)\n",
               bytes.size(), (unsigned long long)state.emu_usec, i + 1, g_events.size());
        fflush(stdout);
        if (i == g_done) {
          g_done++;
          if (g_done == g_events.size())
            printf("[input-script] sequence complete\n");
        }
        continue;
      }
      break;
    }
    if (ev.key == Key::Uart || ev.key == Key::UartFile) {
      if (state.uart_rail(1)) {
        fprintf(stderr, "[input-script] %s skipped: right Joy-Con owns UART-B\n", key_name(ev.key));
        if (++g_done == g_events.size()) printf("[input-script] sequence complete\n");
        continue;
      }
      if (now >= ev.at_us && !ev.pressed) {
        std::string bytes = ev.data;
        if (ev.key == Key::UartFile) {
          bytes.clear();
          if (FILE *f = fopen(ev.data.c_str(), "rb")) {
            char buf[4096];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
              bytes.append(buf, n);
            fclose(f);
          } else {
            fprintf(stderr, "[input-script] cannot open UARTFILE '%s'\n",
                    ev.data.c_str());
          }
        }
        for (unsigned char ch : bytes)
          state.uart_rx_fifo[1].push_back(ch);
        ev.pressed = ev.released = true;
        printf("[input-script] UART_B <- %zu byte(s) @%llu us (%zu/%zu)\n",
               bytes.size(), (unsigned long long)state.emu_usec, i + 1, g_events.size());
        fflush(stdout);
        if (i == g_done) {
          g_done++;
          if (g_done == g_events.size())
            printf("[input-script] sequence complete\n");
        }
        continue;
      }
      break;
    }

    if (ev.key == Key::Tap) {
      if (!ev.pressed && now >= ev.at_us) {
        state.tc_pressed.store(true);
        state.touch_post(0x03, ev.x, ev.y);     // FTS4 ENTER
        ev.pressed = true;
        printf("[input-script] TAP down panel=(%u,%u) @%llu us (%zu/%zu)\n",
               ev.x, ev.y, (unsigned long long)state.emu_usec, i + 1, g_events.size());
        fflush(stdout);
        break;
      }
      if (ev.pressed && !ev.released && now >= ev.until_us) {
        state.tc_pressed.store(false);
        state.touch_post(0x04, ev.x, ev.y);     // FTS4 LEAVE
        ev.released = true;
        if (i == g_done) {
          g_done++;
          if (g_done == g_events.size())
            printf("[input-script] sequence complete\n");
        }
      }
      if (!ev.released) break;
      continue;
    }

    std::atomic<bool> *btn = (ev.key == Key::Power)   ? &state.btn_power
                             : (ev.key == Key::VolUp) ? &state.btn_vol_up
                                                      : &state.btn_vol_down;
    if (!ev.pressed && now >= ev.at_us) {
      btn->store(true);
      ev.pressed = true;
      printf("[input-script] %s down @%llu us (%zu/%zu)\n", key_name(ev.key),
             (unsigned long long)state.emu_usec, i + 1, g_events.size());
      fflush(stdout);
      // Even if the release is already due - a FLOW_CTLR sleep can jump the
      // clock past it within one batch - the payload has to run with the
      // button down at least once, or it never sees the press.
      break;
    }
    if (ev.pressed && !ev.released && now >= ev.until_us) {
      btn->store(false);
      ev.released = true;
      if (i == g_done) {
        g_done++;
        if (g_done == g_events.size())
          printf("[input-script] sequence complete\n");
      }
    }
    if (!ev.released) break; // keep this event current until it's let go
  }
}

void input_script_restart(EmuState &state) {
  g_pause_us = 0;
  for (Event &ev : g_events)
    ev.pressed = ev.released = ev.matched = false;
  g_done = 0;
  state.btn_power = false;
  state.btn_vol_up = false;
  state.btn_vol_down = false;
}
