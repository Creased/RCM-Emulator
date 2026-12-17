/*
 * RCM Payload Emulator - Main Entry Point
 *
 * Loads an RCM binary payload (.bin), initializes ARM32 emulation
 * via Unicorn Engine, sets up T210 memory map and MMIO hooks,
 * and runs the payload with SDL2 display output.
 *
 * Usage: ./rcm_emu <payload.bin>
 */

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <chrono>
#include <vector>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>

#include <unicorn/unicorn.h>

#include "emu_state.h"
#include "platform.h"
#include "payload_picker.h"
#include "trace.h"
#include "t210/bpmp.h"
#include "t210/ccplex.h"
#include "t210/adsp.h"
#include "t210/adma.h"
#include "t210/dock.h"
#include "t210/memory_map.h"
#include "t210/mmio.h"
#include "t210/write_hook.h"
#include "display/sdl_display.h"
#include "display/config_window.h"
#include "display/console_window.h"
#include "input_script.h"

// Low 16 MB of the map (NULL-pointer writes land there); freed at exit.
static uint8_t *g_low_ptr = nullptr;

// Scripted-navigation progress (--auto-pin-recovery, --auto-te-script). A
// soft reboot restarts both, as it restarts the emulated clock they run on.
struct AutoScripts {
    int      pin_stage = 0;
    uint64_t pin_t = 0;
    int      pin_logged_stage = -1;
    size_t   te_idx = 0;
};
static AutoScripts g_auto;

// The IPL framebuffer starts out in hekate's background colour (0x1B1B1B),
// at power-on and again after a reboot has handed DRAM back zeroed.
static void fill_fb_background(EmuState *state) {
    for (size_t i = 0; i < FB_SIZE; i += 4) {
        state->fb_ptr[i + 0] = 0x1B; // B
        state->fb_ptr[i + 1] = 0x1B; // G
        state->fb_ptr[i + 2] = 0x1B; // R
        state->fb_ptr[i + 3] = 0xFF; // A
    }
}

// ==================== Payload Loading ====================

static uint8_t *load_payload(const char *path, size_t *out_size) {
    FILE *f = platform_fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "[error] Cannot open payload: %s\n", path);
        return nullptr;
    }

    long len = -1;
    if (fseek(f, 0, SEEK_END) == 0)
        len = ftell(f);
    if (len <= 0 || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        fprintf(stderr, "[error] Payload is empty or unreadable: %s\n", path);
        return nullptr;
    }
    size_t size = (size_t)len;

    uint8_t *buf = (uint8_t *)malloc(size);
    if (!buf) {
        fclose(f);
        fprintf(stderr, "[error] Failed to allocate %zu bytes\n", size);
        return nullptr;
    }

    size_t nread = fread(buf, 1, size, f);
    if (nread != size) {
        fprintf(stderr, "[warning] Short read: %zu/%zu bytes\n", nread, size);
        size = nread;
    }
    fclose(f);

    *out_size = size;
    printf("[loader] Loaded payload: %s (%zu bytes / %.1f KB)\n", path, size, size / 1024.0);

    // Try to identify the payload
    if (size >= 0x120) {
        uint32_t magic = *(uint32_t *)(buf + 0x118);
        if (magic == 0x43544349) { // "ICTC" - hekate
            uint32_t ver = *(uint32_t *)(buf + 0x11C);
            int major = (ver & 0xFF) - '0';
            int minor = ((ver >> 8) & 0xFF) - '0';
            int hotfix = ((ver >> 16) & 0xFF) - '0';
            printf("[loader] Detected: Hekate v%d.%d.%d\n", major, minor, hotfix);
        } else if (magic == 0x4E595849) { // "IXYN" - Nyx
            printf("[loader] Detected: Nyx GUI\n");
        } else {
            printf("[loader] Unknown payload type (magic: 0x%08X)\n", magic);
        }
    }

    return buf;
}

// ==================== Emulation Setup ====================

static uc_engine *setup_emulation(EmuState *state, uint8_t *payload, size_t payload_size) {
    uc_engine *uc;
    uc_err err;
    
    // Open Unicorn in ARM32 mode with Thumb support
    err = uc_open(UC_ARCH_ARM, UC_MODE_ARM, &uc);
    if (err != UC_ERR_OK) {
        fprintf(stderr, "[error] uc_open failed: %s\n", uc_strerror(err));
        return nullptr;
    }
    state->uc = uc;

    // No UC_HOOK_CODE anywhere: a per-instruction callback keeps Unicorn off
    // its fast path for every block it covers. This used to register three
    // of them (one of them twice) - an instruction-trace ring buffer nothing
    // read, a NOP-slide check that did a uc_mem_read per instruction, and
    // the clock. The clock and the NOP-slide check now run once per block
    // (t210/bpmp.cpp).

    // Enable VFP/NEON
    uint32_t cpacr = 0x00F00000;
    uc_reg_write(uc, UC_ARM_REG_C1_C0_2, &cpacr);

    // Map IRAM (16MB)
    state->iram_ptr = (uint8_t *)calloc(1, IRAM_SIZE);
    err = uc_mem_map_ptr(uc, IRAM_BASE, IRAM_SIZE, UC_PROT_ALL, state->iram_ptr);
    if (err != UC_ERR_OK) {
        fprintf(stderr, "[error] Failed to map IRAM: %s\n", uc_strerror(err));
        uc_close(uc);
        return nullptr;
    }
    printf("[emu] Mapped IRAM: 0x%08llX - 0x%08llX (%u KB)\n",
           (unsigned long long)IRAM_BASE,
           (unsigned long long)(IRAM_BASE + IRAM_SIZE),
           (unsigned)(IRAM_SIZE / 1024));

    // ---- Map DRAM as one contiguous region ----
    // 0x80000000 .. 0x100000000, i.e. the whole 32-bit-addressable DRAM window
    // the BPMP can reach. This used to be two islands (256 MB at 0x80000000
    // plus 1 GB at 0xC0000000) with a 768 MB hole between them; a payload that
    // walks RAM - a memory tester marching over the reported DRAM size - fell
    // straight into that hole and took an unmapped-access fault partway
    // through. One contiguous block removes the hole and matches what real
    // hardware presents.
    //
    // Allocated host-side as demand-zero pages (zeroed_alloc), so the full
    // 2 GB is only ever resident if a payload actually touches all of it, and
    // kept as a host pointer so a soft reboot can hand it back zeroed: Nyx
    // loads here and its file-static SD/eMMC caches would otherwise survive.
    state->dram_low_ptr = zeroed_alloc(DRAM_WINDOW_SIZE);
    if (!state->dram_low_ptr) {
        fprintf(stderr, "[error] Failed to allocate %zu MB DRAM host buffer\n",
                (size_t)(DRAM_WINDOW_SIZE / (1024 * 1024)));
        uc_close(uc);
        return nullptr;
    }
    err = uc_mem_map_ptr(uc, DRAM_BASE, DRAM_WINDOW_SIZE, UC_PROT_ALL,
                         state->dram_low_ptr);
    if (err != UC_ERR_OK) {
        fprintf(stderr, "[error] Failed to map DRAM: %s\n", uc_strerror(err));
        uc_close(uc);
        return nullptr;
    }
    printf("[emu] Mapped DRAM: 0x%08llX - 0x%09llX (%zu MB, contiguous)\n",
           (unsigned long long)DRAM_BASE,
           (unsigned long long)(DRAM_BASE + DRAM_WINDOW_SIZE),
           (size_t)(DRAM_WINDOW_SIZE / (1024 * 1024)));

    // dram_ptr keeps its historical meaning ("high DRAM at 0xC0000000") as a
    // view into the same block, so existing 0xC0000000-relative code is
    // unchanged.
    state->dram_ptr = state->dram_low_ptr + (0xC0000000ULL - DRAM_BASE);
    state->dma.bind(state->iram_ptr, IRAM_SIZE, state->dram_low_ptr, DRAM_WINDOW_SIZE);
    if (state->dram_4g) {
        // The 32-bit BPMP can only see the low bank. Map the high bank on
        // each A57 at power-on, and let bus masters address it through MC.
        state->dram_high_ptr = zeroed_alloc(DRAM_WINDOW_SIZE);
        if (!state->dram_high_ptr) {
            fprintf(stderr, "[error] Failed to allocate high DRAM\n");
            uc_close(uc);
            zeroed_free(state->dram_low_ptr, DRAM_WINDOW_SIZE);
            return nullptr;
        }
        state->dma.bind_high(state->dram_high_ptr, DRAM_WINDOW_SIZE);
    }
    const char *track = std::getenv("RCM_EMU_TRACK_WRITES");
    if (track && !std::strcmp(track, "1")) {
        state->writes.bind(state->iram_ptr, state->dram_low_ptr);
        if (state->dram_high_ptr)
            state->writes.bind_high(state->dram_high_ptr, DRAM_WINDOW_SIZE);
        state->dma.track_writes(&state->writes);
        track_cpu_stores(uc, state->writes);
    }

    // ---- Map Framebuffer pointer ----
    state->fb_ptr = state->dram_low_ptr + (FB_BASE - DRAM_BASE);
    fill_fb_background(state);
    printf("[emu] Defined FB:   0x%08llX - 0x%08llX (%u MB)\n",
           (unsigned long long)FB_BASE,
           (unsigned long long)(FB_BASE + FB_SIZE),
           (unsigned)(FB_SIZE / (1024 * 1024)));

    // ---- Map low memory (16MB @ 0x0) ----
    // hekate seems to do a memset(0, ...) for clear screen if some ptr is NULL.
    // This covers the iROM range (0x100000, 96 KB) too, as zero-filled RAM:
    // there are no BootROM contents to show, and Hekate's "Bootrom Info" /
    // "Dump Bootrom" read it without faulting. (A read-only iROM map on top
    // of this used to be attempted as well; it overlapped, so it always
    // failed, unnoticed - and a read-only iROM would fault the NULL-pointer
    // clear above.)
    g_low_ptr = (uint8_t *)calloc(1, 0x01000000);
    err = g_low_ptr ? uc_mem_map_ptr(uc, 0, 0x01000000, UC_PROT_ALL, g_low_ptr)
                    : UC_ERR_NOMEM;
    if (err != UC_ERR_OK) {
        fprintf(stderr, "[error] Failed to map low memory: %s\n", uc_strerror(err));
        uc_close(uc);
        return nullptr;
    }

    // ---- Nyx Storage (16MB @ 0xED000000) ----
    // Already mapped as part of 2GB DRAM chunk

    // Peripherals are all mapped by mmio_init() below as MMIO windows. PWM,
    // SDMMC1, RTC/PMC and SYSREG used to be mapped here first as plain RAM,
    // which only worked because MMIO was a pair of address-range hooks over
    // whatever happened to be mapped.

    // The IPATCH CAM at 0x6001DC00 is zero-mapped so the ipatches table
    // renders empty (which matches an unpatched SoC).
    err = uc_mem_map(uc, 0x6001D000, 0x1000, UC_PROT_ALL);
    if (err != UC_ERR_OK)
        fprintf(stderr, "[warn] IPATCH page not mapped: %s\n", uc_strerror(err));

    // ---- heap region (32MB @ 0x90000000) ----
    // Already mapped as part of 2GB DRAM chunk

    // ---- Copy payload to IRAM at IPL_LOAD_ADDR ----
    size_t copy_size = payload_size;
    if (copy_size > IRAM_SIZE - (IPL_LOAD_ADDR - IRAM_BASE)) {
        copy_size = IRAM_SIZE - (IPL_LOAD_ADDR - IRAM_BASE);
        printf("[loader] Warning: payload truncated to %zu bytes\n", copy_size);
    }
    memcpy(state->iram_ptr + (IPL_LOAD_ADDR - IRAM_BASE), payload, copy_size);
    printf("[emu] Payload copied to IRAM @ 0x%08llX\n", (unsigned long long)IPL_LOAD_ADDR);

    // ---- Set initial register state ----
    uint32_t sp = IPL_STACK_ADDR;
    uint32_t pc = IPL_LOAD_ADDR;

    uc_reg_write(uc, UC_ARM_REG_SP, &sp);
    uc_reg_write(uc, UC_ARM_REG_PC, &pc);

    printf("[emu] Initial PC=0x%08X SP=0x%08X\n", pc, sp);

    // ---- Peripherals and the deterministic clock ----
    mmio_init(uc, state);
    bpmp_attach(uc, state);
    printf("[emu] MMIO windows mapped\n");

    return uc;
}

static constexpr uint64_t CPU0_QUANTUM_US = 250;

static bool other_cores_running() {
    return ccplex_any_running() || adsp_running();
}

static void run_other_cores(EmuState *state) {
    uart_tick(state);
    gpio_touch_tick(state);
    ccplex_run(state, state->emu_usec);
    adsp_run(state, state->emu_usec);
    audio_tick(state);
}

static void refresh_display(EmuState &state) {
    using namespace std::chrono;
    static auto last = steady_clock::now();
    auto now = steady_clock::now();
    if (now - last < milliseconds(16)) return;
    sdl_display_update(&state, state.uc);
    config_window_render(&state);
    console_window_render(&state);
    last = now;
}

static void service_inputs(EmuState &state) {
    // Scripted button input (--input-script).
    input_script_tick(state);
    // Keyboard VOL presses end after their fixed guest duration.
    for (int k = 0; k < 2; k++) {
        std::atomic<uint64_t> &until = k ? state.kbd_vol_down_until : state.kbd_vol_up_until;
        std::atomic<bool> &btn = k ? state.btn_vol_down : state.btn_vol_up;
        uint64_t u = until.load();
        if (u && state.emu_usec >= u) {
            until = 0;
            btn = false;
            printf("[input] UP   %s @emu_usec=%llu\n", k ? "VOL_DOWN" : "VOL_UP  ",
                   (unsigned long long)state.emu_usec);
        }
    }
    bpmp_sample_gpio(&state);
    uint64_t release = state.kbd_vol_up_until.load();
    uint64_t due = std::min(input_script_deadline(), release ? release : UINT64_MAX);
    // A script can have two actions due together. Let the guest observe
    // the first before ending another block for the second.
    state.gpio_input_us = std::max(due, state.emu_usec + 1);
}

// Complete the HALT store only once an eligible source has fired. Stopping
// Unicorn inside an MMIO callback would instead restart the whole block,
// including any stores preceding HALT. CPU0 and the watchdog keep running.
void bpmp_sleep(EmuState *s, uint64_t until, bool wake_irq) {
    auto &events = s->bpmp_events;
    uint64_t poll = s->emu_usec + 10000;
    bpmp_tick(s);
    if (events.gpio_enabled() || wake_irq) service_inputs(*s);
    while (s->running && !s->reboot_requested && !s->lp0.sleeping && s->emu_usec < until &&
           !(wake_irq && events.irq() >= 0)) {
        uint64_t next = std::min(until, events.wake_deadline(wake_irq));
        if (!wake_irq && next == UINT64_MAX) break;
        // Even a timer-only wait must latch an edge if PX6 changes twice
        // before the deadline. Only the selected sources can end the wait.
        bool poll_inputs = wake_irq || events.gpio_enabled();
        if (poll_inputs) {
            next = std::min(next, poll);
            next = std::min(next, s->gpio_input_us);
        }
        if (other_cores_running()) next = std::min(next, s->emu_usec + CPU0_QUANTUM_US);

        s->bpmp_slept_us += next - s->emu_usec;
        s->emu_usec = next;
        bpmp_clock_jumped();
        if (other_cores_running()) {
            run_other_cores(s);
            dock_tick(s);
        }
        bpmp_tick(s);
        display_tick(s);
        if (!poll_inputs || s->reboot_requested) continue;

        // A button can be the only possible wake source. Keep accepting
        // live input and reset/quit even with CPU0 off and no armed timer.
        if (next >= poll) {
            poll = next + 10000;
            do {
                if (!sdl_display_poll_events(s, s->uc)) {
                    s->running = false;
                    break;
                }
                refresh_display(*s);
                if (s->paused) std::this_thread::sleep_for(std::chrono::milliseconds(10));
            } while (s->paused && s->running && !s->reboot_requested);
            if (!s->running || s->reboot_requested) break;
            if (!other_cores_running() && input_script_deadline() == UINT64_MAX &&
                events.wake_deadline() == UINT64_MAX && until == UINT64_MAX)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        service_inputs(*s);
    }
    if (!s->running || s->reboot_requested || s->lp0.sleeping)
        uc_emu_stop(s->uc);
}

// LP0 stops all processors. Only the always-on clock, buttons and script
// advance. Poll the host in real time when no scripted event is pending.
static void lp0_step(EmuState &state) {
    uint64_t deadline = input_script_deadline();
    if (deadline == UINT64_MAX)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    uint64_t next = std::min(state.emu_usec + 10000, deadline);
    if (next > state.emu_usec) {
        state.bpmp_slept_us += next - state.emu_usec;
        state.emu_usec = next;
    }
    input_script_tick(state);
    uint32_t entry = pmc_lp0_poll(&state);
    if (!entry)
        return;

    // Warmboot code may have been replaced by another core or DMA.
    auto *uc = state.uc;
    bpmp_clock_reset();
    state.writes.invalidate();
    uc_ctl_remove_cache(uc, 0, 0x01000000);
    uc_ctl_remove_cache(uc, IRAM_BASE, IRAM_BASE + IRAM_SIZE);
    uc_ctl_remove_cache(uc, DRAM_BASE, DRAM_BASE + DRAM_WINDOW_SIZE);
    uint32_t cpsr = 0x1D3, sp = IPL_STACK_ADDR, zero = 0;
    uc_reg_write(uc, UC_ARM_REG_CPSR, &cpsr);
    for (int reg = UC_ARM_REG_R0; reg <= UC_ARM_REG_R12; ++reg)
        uc_reg_write(uc, reg, &zero);
    uc_reg_write(uc, UC_ARM_REG_LR, &zero);
    uc_reg_write(uc, UC_ARM_REG_SP, &sp);
    uc_reg_write(uc, UC_ARM_REG_PC, &entry);
}

// ==================== Main ====================

// Defined here, declared in trace.h. Off by default - see the note there.
bool emu_trace_enabled = false;

int main(int argc, char *argv[]) {
    if (getenv("RCM_EMU_TRACE"))
        emu_trace_enabled = true;
    // A missing value for another flag must never swallow --overlay and
    // silently enable writes to the original images.
    StorageOptions images;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--trace") == 0)
            emu_trace_enabled = true;
        if (strcmp(argv[i], "--overlay") == 0)
            images.overlay = true;
    }

    // "--fault list" names the faults and exits. Scanned here, like --trace,
    // so it works without a payload: it is how you find the names to use.
    for (int i = 1; i + 1 < argc; i++)
        if (strcmp(argv[i], "--fault") == 0 && strcmp(argv[i + 1], "list") == 0) {
            printf("Faults (--fault NAME, or NAME=dead under [faults] in rcm_emu.ini):\n");
            for (const FaultDef &f : kFaults)
                printf("  %-13s %-4s  %s\n", f.name, f.kind, f.what);
            return 0;
        }

    // Started with no payload - usually a double-click, where a usage line
    // on stderr goes to a console nobody is looking at. Offer the picker
    // instead: drop a file on its window, or press O for the system dialog.
    // Dragging a .bin onto the executable still bypasses all of this, since
    // it arrives as argv[1].
    std::string picked;
    if (argc < 2) {
        picked = payload_picker_run();
        if (picked.empty()) {
            fprintf(stderr, "Usage: %s <payload.bin> [--sd <sd.img>] [--emmc FILE | [--boot0 FILE] [--boot1 FILE] [--rawnand FILE_OR_PREFIX]] [--overlay] [--dram 2G|4G] [--load FILE@ADDR] [--prod-keys <prod.keys>] [--oem erista|mariko] [--display-diagnostics] [--joycon none|left|right|both] [--bt-radio healthy|faulty|absent] [--wifi-radio healthy|faulty|absent] [--fault NAME[,NAME]|list]\n", argv[0]);
            fprintf(stderr, "\nControls:\n");
            fprintf(stderr, "  Arrow Up/Down = VOL+/VOL- buttons\n");
            fprintf(stderr, "  Enter         = POWER button\n");
            fprintf(stderr, "  Escape        = Quit\n");
            fprintf(stderr, "  F8            = Save raw guest FB to fb_dump_NNNN.raw\n");
            return 1;
        }
    }

    // Everything below indexes argv, so present the picked file as argv[1].
    const char *payload_arg = picked.empty() ? argv[1] : picked.c_str();

    printf("=== RCM Payload Emulator ===\n");
    printf("Using Unicorn Engine for ARM32 emulation\n\n");

    // Initialize emulator state
    EmuState state = {};
    state.init_fuse_defaults();
    // Overlay any saved hardware tweaks from rcm_emu.ini (cwd-relative).
    // The load is additive — missing keys keep the defaults set above.
    if (config_window_load_ini(&state, "rcm_emu.ini")) {
        printf("[config] Loaded rcm_emu.ini\n");
    }

    // Load payload binary
    size_t payload_size = 0;
    uint8_t *payload = load_payload(payload_arg, &payload_size);
    if (!payload) return 1;

    // Parse additional arguments for storage. Configuration state
    // (is_mariko, fuses, panel ID, battery values, ...) lives in
    // rcm_emu.ini and is loaded by config_window_load_ini() above.
    // CLI flags only point at on-disk images and one explicit override
    // (--oem) that lets you re-run the same payload+ini with a different
    // SoC family without editing the ini.  Any auto-derivation from
    // BOOT0 was deliberately removed: the emulator must not silently
    // contradict the ini, otherwise "patch the ini and re-run" stops
    // being a deterministic loop.
    const char *prod_keys_path = nullptr;

    for (int i = 2; i < argc; i++) {
        std::string *path = nullptr;
        if (strcmp(argv[i], "--sd") == 0) path = &images.sd;
        else if (strcmp(argv[i], "--emmc") == 0) path = &images.emmc;
        else if (strcmp(argv[i], "--boot0") == 0) path = &images.boot0;
        else if (strcmp(argv[i], "--boot1") == 0) path = &images.boot1;
        else if (strcmp(argv[i], "--rawnand") == 0) path = &images.rawnand;
        if (path) {
            if (!path->empty() || i + 1 >= argc || !argv[i + 1][0] ||
                strncmp(argv[i + 1], "--", 2) == 0) {
                fprintf(stderr, "[storage] %s requires exactly one path\n", argv[i]);
                free(payload);
                return 1;
            }
            *path = argv[++i];
        } else if (strcmp(argv[i], "--prod-keys") == 0 && i + 1 < argc) {
            prod_keys_path = argv[++i];
        } else if (strcmp(argv[i], "--dram") == 0) {
            const char *size = i + 1 < argc ? argv[++i] : "";
            if (strcmp(size, "2G") && strcmp(size, "4G")) {
                fprintf(stderr, "[error] --dram expects 2G or 4G\n");
                return 1;
            }
            state.dram_4g = !strcmp(size, "4G");
        } else if (strcmp(argv[i], "--display-diagnostics") == 0) {
            state.display_diagnostics = true;
        } else if (strcmp(argv[i], "--joycon") == 0) {
            std::string side = i + 1 < argc ? argv[++i] : "";
            if (side != "none" && side != "left" && side != "right" && side != "both") {
                fprintf(stderr, "[emu] --joycon expects none, left, right or both\n");
                return 1;
            }
            state.set_joycon_attached(false, side == "left" || side == "both");
            state.set_joycon_attached(true, side == "right" || side == "both");
            printf("[emu] Wired Joy-Cons: %s (left UART-C, right UART-B)\n", side.c_str());
        } else if (strcmp(argv[i], "--dock") == 0 && i + 1 < argc) {
            // What is on the USB-C port. Same contract as --oem: overrides
            // the ini. "nintendo", "thirdparty" (Ugreen-style), "charger",
            // "none"; append ":notv" for a dock with nothing on its HDMI,
            // ":clone" for one that answers the reads HOS docks with but
            // not the LED or hub messages, ":mute" for one that answers
            // none of the Nintendo dock's own messages, ":latehpd" for a
            // TV whose HPD comes 25 s after DisplayPort is configured.
            const char *d = argv[++i];
            uint8_t k = 0xFF;
            if (!strncmp(d, "nintendo", 8)) k = 1;
            else if (!strncmp(d, "thirdparty", 10) || !strncmp(d, "ugreen", 6)) k = 2;
            else if (!strncmp(d, "charger", 7)) k = 3;
            else if (!strncmp(d, "none", 4)) k = 0;
            if (k == 0xFF) {
                fprintf(stderr, "[emu] Unknown --dock '%s'; expected nintendo, thirdparty, charger or none\n", d);
                return 1;
            }
            state.dock_kind = k;
            state.dock_tv = strstr(d, ":notv") == nullptr;
            state.dock_clone = strstr(d, ":mute") ? 2 : strstr(d, ":clone") ? 1 : 0;
            state.dock_late_hpd = strstr(d, ":latehpd") != nullptr;
            printf("[emu] Dock: %s%s [overrides ini]\n", d, "");
        } else if (strcmp(argv[i], "--oem") == 0 && i + 1 < argc) {
            const char *oem = argv[++i];
            if (strcmp(oem, "mariko") == 0 || strcmp(oem, "t210b01") == 0) {
                state.is_mariko = true;
                state.pmic_otp  = 0x53;
                printf("[emu] OEM: Mariko (T210B01) [overrides ini]\n");
            } else if (strcmp(oem, "erista") == 0 || strcmp(oem, "t210") == 0) {
                state.is_mariko = false;
                state.pmic_otp  = 0x35;
                printf("[emu] OEM: Erista (T210) [overrides ini]\n");
            } else {
                fprintf(stderr, "[emu] Unknown --oem value '%s'; expected 'erista' or 'mariko'\n", oem);
            }
        } else if (strcmp(argv[i], "--bt-radio") == 0 && i + 1 < argc) {
            // Bluetooth radio behaviour. Same contract as --oem: the ini is
            // the source of truth, this is the one-shot override that lets
            // the same payload+ini be re-run against a dead radio.
            const char *mode = argv[++i];
            uint8_t sel = BT_RADIO_HEALTHY;
            if (bt_radio_parse(mode, &sel)) {
                state.bt_radio = sel;
                printf("[emu] BT radio: %s [overrides ini]\n", bt_radio_name(sel));
            } else {
                fprintf(stderr, "[emu] Unknown --bt-radio value '%s'; expected"
                                " 'healthy', 'faulty' or 'absent'\n", mode);
            }
        } else if (strcmp(argv[i], "--usb-host") == 0) {
            // A PC on the USB-C port: it enumerates whatever gadget the
            // payload brings up and, for mass storage, reads it back - or,
            // given "nbd[:port]", serves the disk over NBD.
            state.usb_host = true;
            if (i + 1 < argc && strncmp(argv[i + 1], "nbd", 3) == 0 &&
                (argv[i + 1][3] == 0 || argv[i + 1][3] == ':')) {
                const char *arg = argv[++i];
                unsigned long port = 10809;       // the NBD port
                char *end = nullptr;
                if (arg[3] == ':')
                    port = strtoul(arg + 4, &end, 10);
                if (port == 0 || port > 65535 || (end && *end)) {
                    fprintf(stderr, "[emu] Bad --usb-host value '%s'; expected"
                                    " nbd or nbd:<port>\n", arg);
                    port = 10809;
                }
                state.usb_nbd_port = (uint16_t)port;
                printf("[emu] USB host connected, serving mass storage over"
                       " NBD on port %lu [overrides ini]\n", port);
            } else {
                state.usb_nbd_port = 0;
                printf("[emu] USB host connected [overrides ini]\n");
            }
        } else if (strcmp(argv[i], "--fault") == 0 && i + 1 < argc) {
            // Kill a chip or a rail. Repeatable, and comma lists work too.
            // Adds to whatever the ini set: a fault is a one-shot override
            // the same way --oem is, so the same payload+ini can be re-run
            // against broken hardware. ("--fault list" is handled at the top
            // of main, before a payload is needed.)
            const char *arg = argv[++i];
            char buf[256];
            snprintf(buf, sizeof(buf), "%s", arg);
            for (char *tok = strtok(buf, ","); tok; tok = strtok(nullptr, ",")) {
                if (const FaultDef *f = fault_find(tok)) {
                    state.faults |= f->id;
                } else {
                    fprintf(stderr, "[emu] Unknown --fault '%s'; expected one of:", tok);
                    for (const FaultDef &d : kFaults)
                        fprintf(stderr, " %s", d.name);
                    fprintf(stderr, " (or 'list')\n");
                }
            }
        } else if (strcmp(argv[i], "--wifi-radio") == 0 && i + 1 < argc) {
            // WLAN half of the same package, on PCIe. 'faulty' means
            // something different here from the Bluetooth side: the link
            // trains and config space enumerates, but the radio die behind
            // the PCIe front-end is dead. See WifiRadioMode in emu_state.h.
            const char *mode = argv[++i];
            uint8_t sel = WIFI_RADIO_HEALTHY;
            if (wifi_radio_parse(mode, &sel)) {
                state.wifi_radio = sel;
                printf("[emu] Wi-Fi radio: %s [overrides ini]\n",
                       wifi_radio_name(sel));
            } else {
                fprintf(stderr, "[emu] Unknown --wifi-radio value '%s'; expected"
                                " 'healthy', 'faulty' or 'absent'\n", mode);
            }
        }
    }

    // Say which hardware is broken before anything runs, so a capture can
    // never be mistaken for one from a healthy console.
    for (const FaultDef &f : kFaults)
        if (state.faults.load() & f.id)
            printf("[fault] %s (%s): %s\n", f.name, f.kind, f.what);

    if (prod_keys_path) {
        extern int se_engine_load_prod_keys(const char *);
        se_engine_load_prod_keys(prod_keys_path);
    }

    // Auto-script flag: feed a deterministic button sequence after the menu
    // has settled. Useful for capturing the PIN recovery flow non-interactively
    // (e.g. when verifying a fix without manually clicking through the SDL window).
    bool auto_pin_recovery = false;
    bool auto_te_script    = false;
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "--auto-pin-recovery") == 0) auto_pin_recovery = true;
        else if (strcmp(argv[i], "--auto-te-script") == 0) auto_te_script = true;
        // Generic scripted button input, for menu-driven payloads that can't
        // be driven any other way from a headless / CI run.
        else if (strcmp(argv[i], "--input-script") == 0 && i + 1 < argc) {
            // A script that does not parse would leave a CI run idling until
            // its timeout with nothing pressed; stop here instead.
            if (!input_script_load(argv[++i])) {
                fprintf(stderr, "[error] --input-script could not be loaded\n");
                return 1;
            }
        }
    }

    // Default to sd.img in the working directory when --sd is not given, so the
    // payload mounts a real FAT volume instead of failing on an empty card
    // ("f_mount failed (13)" / NO FAT at init). Explicit --sd always wins.
    if (images.sd.empty() && access("sd.img", F_OK) == 0) {
        images.sd = "sd.img";
        printf("[emu] No --sd given; defaulting to sd.img\n");
    }
    std::string storage_error;
    if (!state.storage.open(images, storage_error)) {
        fprintf(stderr, "[storage] %s\n", storage_error.c_str());
        free(payload);
        return 1;
    }
    if (!images.sd.empty()) printf("[emu] SD image opened: %s\n", images.sd.c_str());
    if (!images.emmc.empty()) printf("[emu] Combined eMMC opened: %s\n", images.emmc.c_str());
    if (!images.boot0.empty()) printf("[emu] BOOT0 image opened: %s\n", images.boot0.c_str());
    if (!images.boot1.empty()) printf("[emu] BOOT1 image opened: %s\n", images.boot1.c_str());
    if (!images.rawnand.empty())
        printf("[emu] GPP rawnand opened (%zu parts): %s\n",
               state.storage.gpp.parts(), images.rawnand.c_str());
    printf("[storage] %s\n", images.overlay
           ? "Disposable writes in RAM (base images opened read-only)"
           : "Direct writes to mounted images");

    // With no image the slot starts empty. The config window can still
    // insert a blank card and exercise the existing card-detect path.
    if (!state.storage.sd.backed() && state.sd_inserted.load()) {
        state.sd_inserted = false;
        printf("[emu] No SD image: the SD slot is empty\n");
    }

    // Setup ARM emulation. Hold on to the payload buffer in EmuState so the
    // soft-reboot path (config window "Reboot" button) can re-write it into
    // IRAM without re-reading from disk.
    uc_engine *uc = setup_emulation(&state, payload, payload_size);
    state.payload_ptr = payload;
    state.payload_len = payload_size;
    if (!uc) { free(payload); return 1; }

    // --load FILE@ADDR (repeatable): place a file in DRAM before the payload
    // starts, the way a bootloader would have left a kernel and its device
    // tree there. The payload decides what to do with it.
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "--load") != 0)
            continue;
        const char *spec = i + 1 < argc ? argv[++i] : "";
        const char *at = strrchr(spec, '@');
        char *end = nullptr;
        errno = 0;
        uint64_t addr = at ? strtoull(at + 1, &end, 0) : 0;
        if (!at || at == spec || end == at + 1 || *end || errno || at[1] == '-') {
            fprintf(stderr, "[error] --load expects FILE@ADDR, got '%s'\n", spec);
            return 1;
        }
        std::string path(spec, at - spec);
        FILE *f = fopen(path.c_str(), "rb");
        if (!f) {
            fprintf(stderr, "[error] --load cannot open '%s'\n", path.c_str());
            return 1;
        }
        long len = fseek(f, 0, SEEK_END) == 0 ? ftell(f) : -1;
        const uint64_t limit = state.dram_high_ptr ? DRAM_4G_END : DRAM_HIGH_BASE;
        if (len < 0 || fseek(f, 0, SEEK_SET) || addr < DRAM_BASE ||
            addr >= limit || (uint64_t)len > limit - addr) {
            fprintf(stderr, "[error] --load '%s' (%ld bytes) does not fit in DRAM at 0x%llX\n",
                    path.c_str(), len, (unsigned long long)addr);
            fclose(f);
            return 1;
        }
        size_t got = 0;
        while (got < (size_t)len) {
            uint64_t pos = addr + got;
            bool high = pos >= DRAM_HIGH_BASE;
            uint8_t *bank = high ? state.dram_high_ptr : state.dram_low_ptr;
            size_t offset = pos - (high ? DRAM_HIGH_BASE : DRAM_BASE);
            size_t n = std::min<size_t>(len - got, DRAM_WINDOW_SIZE - offset);
            if (fread(bank + offset, 1, n, f) != n) {
                fprintf(stderr, "[error] --load short read from '%s'\n", path.c_str());
                fclose(f);
                return 1;
            }
            got += n;
        }
        fclose(f);
        printf("[loader] --load %s: %zu bytes at 0x%08llX\n", path.c_str(), got,
               (unsigned long long)addr);
    }

    // Initialize SDL2 display
    if (!sdl_display_init()) {
        fprintf(stderr, "[error] Failed to initialize display\n");
        uc_close(uc);
        return 1;
    }

    // Initialize the hardware-tweak config window (hidden until 'M' is pressed).
    if (!config_window_init()) {
        fprintf(stderr, "[warn] Config window init failed; M-key menu disabled\n");
    }
    // Initialize the UART console window (hidden until 'C' is pressed).
    if (!console_window_init()) {
        fprintf(stderr, "[warn] Console window init failed; C-key console disabled\n");
    }

    printf("\n[emu] Starting emulation...\n");
    printf("[emu] Esc quit | M hardware config | C UART console\n\n");

    state.display_frame = sdl_display_frame;

    // ---- Emulation loop ----
    // We run emulation in batches, interleaving with SDL event handling
    // and display updates to keep the UI responsive.

    const uint64_t BATCH_INSTRUCTIONS = 100000; // Instructions per batch
    // While CPU0 is running the two cores advance in lockstep slices of this
    // many BPMP instructions (250 us of emulated time). The BPMP polls CPU0's
    // mailbox every 500 us, so neither side ever waits on a stale view of the
    // other for longer than one of its own poll intervals.
    const uint64_t CPU0_QUANTUM_INSTRUCTIONS = CPU0_QUANTUM_US * 10;

    while (state.running) {
        // Process SDL events (keyboard input, window close)
        if (!sdl_display_poll_events(&state, uc)) break;

        // Soft reboot: re-write the payload to IRAM, wipe DRAM (so Nyx and
        // the bootloader's file-static caches reset) and reset PC/SP/clock.
        if (state.reboot_requested.exchange(false)) {
            uc_emu_stop(uc);
            bool cold = state.reboot_cold.exchange(false);
            // The SoC resets as a whole: CPU0 back into reset, the PCIe root
            // complex and every other block back to power-on, the clock's
            // half-counted block gone. A power cycle resets the PMIC too.
            mmio_soft_reset(&state, cold);
            bpmp_clock_reset();
            // Fresh zero pages rather than a memset, which made all 2 GB
            // resident.
            zeroed_reset(state.dram_low_ptr, DRAM_WINDOW_SIZE);
            if (state.dram_high_ptr)
                zeroed_reset(state.dram_high_ptr, DRAM_WINDOW_SIZE);
            state.writes.invalidate();
            fill_fb_background(&state);
            size_t reload = state.payload_len;
            if (reload > IRAM_SIZE - (IPL_LOAD_ADDR - IRAM_BASE))
                reload = IRAM_SIZE - (IPL_LOAD_ADDR - IRAM_BASE);
            uc_mem_write(uc, IPL_LOAD_ADDR, state.payload_ptr, reload);
            // Neither the zeroed DRAM nor uc_mem_write() reaches the engine's
            // code cache, so what the last run translated - a payload it
            // chainloaded over this one's load address, Nyx in DRAM - would
            // run again in place of the fresh bytes. Drop those translations.
            // (Not UC_CTL_TB_FLUSH: on Unicorn 2.0 that memsets the whole
            // 1 GB code buffer, seconds and a gigabyte of RSS per reboot.)
            uc_ctl_remove_cache(uc, 0, 0x01000000);
            uc_ctl_remove_cache(uc, IRAM_BASE, IRAM_BASE + IRAM_SIZE);
            uc_ctl_remove_cache(uc, DRAM_BASE, DRAM_BASE + DRAM_WINDOW_SIZE);
            // Mode first, as at power-on: SVC, ARM state, IRQ/FIQ/async
            // aborts masked. SP is banked, so it is written in that mode.
            uint32_t reset_cpsr = 0x1D3;
            uint32_t reset_pc = IPL_LOAD_ADDR;
            uint32_t reset_sp = IPL_STACK_ADDR;
            uc_reg_write(uc, UC_ARM_REG_CPSR, &reset_cpsr);
            uc_reg_write(uc, UC_ARM_REG_SP,   &reset_sp);
            uc_reg_write(uc, UC_ARM_REG_PC,   &reset_pc);
            state.emu_usec   = 0;
            state.insn_count = 0;
            state.bpmp_slept_us = 0;
            state.touch_phase = 0;
            state.paused = false;
            state.btn_power = false;
            state.btn_vol_up = false;
            state.btn_vol_down = false;
            g_auto = AutoScripts();
            input_script_restart(state);
            printf("[emu] Soft reboot complete (%s, DRAM wiped)\n",
                   cold ? "power cycle" : "SoC reset");
        }

        if (state.lp0.sleeping && !state.paused) {
            lp0_step(state);
            continue;
        }
        if (!state.paused) {
            uint32_t pc, cpsr;
            uc_reg_read(uc, UC_ARM_REG_PC, &pc);
            uc_reg_read(uc, UC_ARM_REG_CPSR, &cpsr);

            // ---- PIN recovery scripted navigation (Lockpick patch menu) ----
            // With EmuNAND grayed out (no emummc.ini), Lockpick's main menu
            // layout effectively becomes:
            //   0: Dump from SysNAND
            //   1: ---  (was EmuNAND, grayed)
            //   2: ---  (caption)
            //   3: Recover Parental PIN  ← target (single VOL_DOWN reaches it)
            // Stage 1: VOL_DOWN to navigate. Stage 2: POWER press-then-release
            // (just long enough for the menu to dispatch recover_pin), then
            // idle so recover_pin's final btn_wait blocks on us — keeps the
            // result text visible in the framebuffer when the run times out.
            if (auto_pin_recovery) {
                int &pin_stage = g_auto.pin_stage;
                uint64_t &pin_t = g_auto.pin_t;
                auto press_release = [&](std::atomic<bool> *btn,
                                          uint64_t hold_us,
                                          uint64_t cooldown_us) {
                    if (state.emu_usec - pin_t < hold_us) {
                        btn->store(true);
                    } else if (state.emu_usec - pin_t < hold_us + cooldown_us) {
                        btn->store(false);
                    } else {
                        pin_t = state.emu_usec;
                        ++pin_stage;
                    }
                };
                if (pin_t == 0 && state.emu_usec > 6000000) {
                    pin_t = state.emu_usec;
                    pin_stage = 1;
                    printf("[emu] Auto PIN recovery armed at emu_usec=%llu\n",
                           (unsigned long long)state.emu_usec);
                }
                int &last_logged_stage = g_auto.pin_logged_stage;
                if (pin_stage != last_logged_stage) {
                    printf("[emu] Auto PIN stage %d at emu_usec=%llu\n", pin_stage,
                           (unsigned long long)state.emu_usec);
                    last_logged_stage = pin_stage;
                }
                switch (pin_stage) {
                  case 1: press_release(&state.btn_vol_down, 1500000, 1500000); break;
                  case 2:
                    if (state.emu_usec - pin_t < 1500000) {
                        state.btn_power.store(true);
                    } else if (state.emu_usec - pin_t < 3000000) {
                        state.btn_power.store(false);
                    } else {
                        printf("[emu] Auto PIN recovery sequence done\n");
                        pin_t = state.emu_usec;
                        pin_stage = 3;
                    }
                    break;
                  case 3: break; // Idle — let recover_pin run to completion.
                  default: break;
                }
            }

            // ---- TegraExplorer scripted nav (recover_pin.te) ----
            // Sequence captured from a manual interactive run on the same
            // testcase (sw051/13.2.1 + TegraExplorer.bin) and replayed
            // verbatim — emu_usec is deterministic, so identical timestamps
            // hit the UI in the same state.
            //
            // Flow: POWER (skip "Grabbing keys... done") → 13×VOL_DOWN
            // (reach recover_pin.te in main menu) → POWER (enter script)
            // → 1×VOL_DOWN (select "Recover from sysmmc") → POWER (run).
            // After the last POWER we idle: returning to TE's main menu
            // means the script crashed/errored; otherwise the PIN stays
            // painted in the framebuffer.
            if (auto_te_script) {
                struct InputEv { uint64_t at_us; char btn; bool down; };
                static const InputEv te_events[] = {
                    // Skip "Grabbing keys... done"
                    {3480000,  'P', true},  {3640000,  'P', false},
                    // 13× VOL_DOWN to recover_pin.te
                    {10080000, 'D', true},  {10460000, 'D', false},
                    {10830000, 'D', true},  {11000000, 'D', false},
                    {11340000, 'D', true},  {11540000, 'D', false},
                    {11850000, 'D', true},  {12010000, 'D', false},
                    {12330000, 'D', true},  {12540000, 'D', false},
                    {12830000, 'D', true},  {13040000, 'D', false},
                    {13360000, 'D', true},  {13580000, 'D', false},
                    {13900000, 'D', true},  {14110000, 'D', false},
                    {14420000, 'D', true},  {14650000, 'D', false},
                    {14980000, 'D', true},  {15210000, 'D', false},
                    {15550000, 'D', true},  {15760000, 'D', false},
                    {16200000, 'D', true},  {16340000, 'D', false},
                    // POWER → enter recover_pin.te
                    {18110000, 'P', true},  {18310000, 'P', false},
                    // VOL_DOWN → select "Recover from sysmmc"
                    {21670000, 'D', true},  {21900000, 'D', false},
                    // POWER → run script
                    {22850000, 'P', true},  {23020000, 'P', false},
                };
                static const size_t te_n = sizeof(te_events)/sizeof(te_events[0]);
                size_t &te_idx = g_auto.te_idx;
                while (te_idx < te_n && state.emu_usec >= te_events[te_idx].at_us) {
                    const InputEv &ev = te_events[te_idx];
                    std::atomic<bool> *btn = (ev.btn == 'P') ? &state.btn_power
                                            : (ev.btn == 'D') ? &state.btn_vol_down
                                            : &state.btn_vol_up;
                    btn->store(ev.down);
                    printf("[auto-te] %s %s @emu_usec=%llu (event %zu/%zu)\n",
                           ev.down ? "DOWN" : "UP  ",
                           ev.btn == 'P' ? "POWER   " :
                           ev.btn == 'D' ? "VOL_DOWN" : "VOL_UP  ",
                           (unsigned long long)state.emu_usec, te_idx + 1, te_n);
                    te_idx++;
                    if (te_idx == te_n)
                        printf("[auto-te] sequence complete; idling for output\n");
                    // A time jump (FLOW_CTLR sleep) can make the release due
                    // in the same tick; the payload must see the press first.
                    if (ev.down)
                        break;
                }
            }

            service_inputs(state);

            // Touch injection for the Nyx GUI popup (eMMC Issues Warning).
            // Nyx initializes after the IPL stage; we inject a tap once enough
            // emulated time has passed for Nyx to load and render its dialog.
            // touch_x/y are portrait coordinates (720x1280 space); Nyx maps them
            // to landscape (1280x720) internally.
            // Default: (360, 640) = portrait center. Tune if the OK button
            // is not hit (e.g. try touch_x=490, touch_y=640 for the actual button).
            if (state.emu_usec > 3000000 && state.touch_phase == 0) {
                state.touch_phase = 1;
                printf("[emu] Touch injection armed: portrait (%d,%d)\n",
                       state.touch_x, state.touch_y);
            }

            // Run a batch of ARM instructions. With CPU0 up, the batch is cut
            // into lockstep slices: the BPMP runs a quantum, then CPU0 runs up
            // to the same emulated time. Scripted input and the display are
            // still serviced once per full batch, as before.
            uint64_t batch_end = state.insn_count + BATCH_INSTRUCTIONS;
            uint64_t parked_left = BATCH_INSTRUCTIONS;
            while (state.running && !state.paused && !state.lp0.sleeping &&
                   state.insn_count < batch_end) {
                if (state.bpmp_halted) {
                    // The BPMP has handed off to the other processors.
                    // Its clock still determines the rate of virtual time.
                    if (!other_cores_running()) {
                        printf("[emu] BPMP halted and CPU0 stopped, shutting down emulator\n");
                        state.running = false;
                        break;
                    }
                    if (parked_left < CPU0_QUANTUM_INSTRUCTIONS)
                        break;
                    parked_left -= CPU0_QUANTUM_INSTRUCTIONS;
                    state.emu_usec += CPU0_QUANTUM_INSTRUCTIONS / 10;
                    state.bpmp_slept_us += CPU0_QUANTUM_INSTRUCTIONS / 10;
                    run_other_cores(&state);
                    if (state.lp0.sleeping) break;
                    bpmp_tick(&state);
                    dock_tick(&state);
                    display_tick(&state);
                    if (state.reboot_requested.load())
                        break;
                    continue;
                }
                uint64_t budget = batch_end - state.insn_count;
                if (other_cores_running() && budget > CPU0_QUANTUM_INSTRUCTIONS)
                    budget = CPU0_QUANTUM_INSTRUCTIONS;

                uc_reg_read(uc, UC_ARM_REG_PC, &pc);
                uc_reg_read(uc, UC_ARM_REG_CPSR, &cpsr);
                uint32_t start_addr = pc;
                if (cpsr & (1 << 5)) start_addr |= 1;

                uc_err err = bpmp_run(uc, &state, start_addr, budget);
                if (err != UC_ERR_OK) {
                    uint32_t error_pc;
                    uc_reg_read(uc, UC_ARM_REG_PC, &error_pc);
                    fprintf(stderr, "\n[emu] FATAL: Emulation error at PC=0x%08X: %s\n", error_pc, uc_strerror(err));
                    state.running = false;
                    break;
                }
                if (state.lp0.sleeping) break;
                // The A57s and audio processor catch up to the BPMP's clock.
                bpmp_tick(&state);
                if (state.reboot_requested.load()) break;
                run_other_cores(&state);
                if (state.lp0.sleeping) break;
                dock_tick(&state);
                display_tick(&state);
                if (state.bpmp_events.gpio_enabled() && state.emu_usec >= state.gpio_input_us)
                    service_inputs(state);
                if (state.reboot_requested.load())
                    break;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        if (!state.lp0.sleeping)
            refresh_display(state);
    }

    // Cleanup
    printf("\n[emu] Shutting down...\n");
    if (state.writes.active())
        printf("[writes] clean frames=%llu dirty frames=%llu\n",
               (unsigned long long)state.writes.clean_count(),
               (unsigned long long)state.writes.dirty_count());

    uint32_t final_pc;
    uc_reg_read(uc, UC_ARM_REG_PC, &final_pc);
    printf("[emu] Final PC: 0x%08X\n", final_pc);

    // Print the instruction that it halted on as well as the previous 8 bytes
    uint16_t final_insn[8];
    if (uc_mem_read(uc, (final_pc & ~1) - 8, final_insn, 16) == UC_ERR_OK) {
        printf("[emu] Final INSNS (-8): %04X %04X %04X %04X %04X %04X %04X %04X\n", 
            final_insn[0], final_insn[1], final_insn[2], final_insn[3],
            final_insn[4], final_insn[5], final_insn[6], final_insn[7]);
    }

    console_window_shutdown();
    config_window_shutdown();
    sdl_display_shutdown();
    adma_reset();
    adsp_reset();
    ccplex_reset(&state);   // close any A57 engines before freeing shared RAM
    uc_close(uc);

    free(state.iram_ptr);
    free(g_low_ptr);
    // dram_ptr is a view into dram_low_ptr's block; only free the base once.
    zeroed_free(state.dram_low_ptr, DRAM_WINDOW_SIZE);
    if (state.dram_high_ptr)
        zeroed_free(state.dram_high_ptr, DRAM_WINDOW_SIZE);
    free(state.payload_ptr);
    // fb_ptr points inside dram_ptr; do not free separately.

    printf("[emu] Done.\n");
    return 0;
}
