# RCM-Emulator

![Hekate running in the emulator](img/hekate.png)

A host-side emulator for Nintendo Switch RCM (Recovery Mode) payloads. Loads a
precompiled `.bin` (Hekate, Lockpick_RCM, TegraExplorer, custom payloads) and
executes its ARM32 code on an emulated Tegra X1 (T210) environment, with a
windowed framebuffer and keyboard input mapped to the Switch hardware buttons.

It is **not** a console emulator. The BPMP (Boot and Power Management
Processor) bootloader stage is what is modelled, plus CPU0 of the main CPU
cluster for payloads that boot it to run bare-metal AArch64 code. You will not
boot Horizon, run NSPs, or load games. The intended use is payload development and scripted
verification, plus security research where iterating on real hardware would be
slow or destructive.

## What it can do

- Run **Hekate** (CTCaer) through the IPL (Initial Program Loader) warning into
  the Nyx GUI.
- Run **Lockpick_RCM** through key derivation. The `--prod-keys` shortcut
  bypasses the parts of the chain that aren't fully modelled.
- Run **TegraExplorer**, including `.te` script execution from an emulated SD
  card.
- Run **hwtest-rcm**'s complete hardware sweep in a few seconds, including its
  Wi-Fi probe, which boots **CPU0** (Cortex-A57, AArch64) to bring up PCIe and
  enumerate the CYW4356 - PCIe answers a CPU-complex master only. See
  [CCPLEX CPU0](#ccplex-cpu0).
- Exercise an [offline BCM4356](#offline-bcm4356-wi-fi) through a guest PCIe
  driver, including scan, association, frame loopback and disconnect.
- Replay deterministic button sequences via `--auto-pin-recovery` or
  `--auto-te-script`, so a payload flow can be exercised from a CI run or a
  one-shot script. `--input-script` scripts buttons and touchscreen taps for
  any payload, and can save the screen at a given point of a run.
- Plug an emulated PC into the USB-C port (`--usb-host`): Nyx's USB mass
  storage and gamepad gadgets enumerate on both the Erista (USB2) and Mariko
  (XUSB) device controllers, and the PC reads a mass storage disk back,
  checks it against the SD image, writes a few sectors back unchanged and
  ejects it. With `--usb-host nbd` the PC serves the disk over NBD instead,
  so it can be mounted on the machine running the emulator.
- Boot a Linux kernel on CPU0 (switchroot's L4T 4.9), with a GIC-400, the
  generic timer, PSCI and the clock controller's reset values for it. See
  [Booting Linux on CPU0](#booting-linux-on-cpu0).
- Put a dock on the USB-C port (`--dock`): a Nintendo dock, a third-party
  USB-C adapter or a Nintendo charger on the BM92T36, the dock's
  DisplayPort-to-HDMI converter on DPAUX1, and a TV in a second window that
  shows what display head B sends through SOR1. hwtest-rcm's Dock Test runs
  its whole handshake and TV link against it.
- Tweak emulated hardware live (battery, charger, thermal, USB-PD, PMIC,
  fuses, SD insertion, the USB host) from a side window. See [Live hardware tweaks](#live-hardware-tweaks).
- Inspect each Tegra UART port (TX history) and inject keystrokes into the
  payload's RX FIFO from a separate console window. See [UART console](#uart-console).
- Read [combined or separate eMMC dumps](#emmc-images-and-disposable-writes)
  and decrypt them with XTS-AES-128 (XEX-based Tweaked-codebook with ciphertext
  stealing) against keys from `prod.keys`.
- Serve a real FAT32 SD image to the payload (`--sd sd.img`). Without one the
  SD slot is empty.

## Quick start

### Build (Linux / WSL)

```bash
sudo apt-get install -y build-essential libunicorn-dev libsdl2-dev
make
```

Booting a kernel on CPU0 needs Unicorn 2.1 or later: 2.0.x, which some
distributions still ship, checks guest accesses by virtual address once the
guest MMU is on. Build one into a prefix and point the Makefile at it, which
links it statically (`make clean` first when switching):

```bash
make UNICORN_DIR=$HOME/opt/unicorn-2.1
ldd rcm_emu | grep unicorn      # prints nothing when the static one is in
```

### Build (Docker)

```bash
docker build -t rcm-emulator .
docker run --rm -v "$(pwd):/work" rcm-emulator
```

### eMMC images and disposable writes

**By default, guest writes modify the mounted files.** Use `--overlay` to
open every SD and eMMC image read-only, including an automatically discovered
`sd.img`. The emulator keeps changed 512-byte sectors in RAM, so memory use
grows with the number of sectors changed. The guest and USB readback see the
same changes across guest reboots. Closing the emulator discards them.

```bash
./rcm_emu payload.bin --overlay --sd sd.img --emmc emmc.img
./rcm_emu payload.bin --overlay --boot0 BOOT0 --boot1 BOOT1 --rawnand rawnand.bin
```

The first command uses one raw image with 4 MiB of BOOT0 at offset 0,
4 MiB of BOOT1 at 4 MiB and the general-purpose partition (GPP) from
8 MiB to the end of the file. The GPP must contain at least one sector.

The second command uses separate files. Each partition is optional.
`--rawnand rawnand.bin` takes either a single GPP file or the common
prefix of consecutive parts `rawnand.bin.00`, `rawnand.bin.01`, and so on.
Parts can have different lengths. Omitted boot partitions read as blank,
and an omitted GPP provides a synthetic partition table.

Use whole 512-byte sectors in all files and at most 4 MiB per standalone
boot image. Startup rejects missing files, gaps, duplicate mounts, a GPP
file alongside split parts with the same prefix, and any combination of
`--emmc` with separate eMMC inputs. Only raw images are supported.

### Build an SD image

`make_sd.py` packages a source folder into a FAT32 image you can pass to
`--sd`. It uses Docker (alpine + dosfstools + mtools), so no `sudo` or loop
mounts are needed.

```bash
python3 make_sd.py --src ./sd_root --out sd.img --size-mb 512
```

`./sd_root` is your usual SD card layout (`bootloader/`, `switch/`, etc.).
The result drops in directly as `--sd sd.img`.

#### Build the SD from scratch (HATS + Parental-PIN-RCM)

This produces a fully populated `sd_root` (Hekate + TegraExplorer + the
PIN-recovery script) and bakes it into `sd.img`:

```bash
# 1. Pull the latest HATS release from sthetix.
HATS_URL=$(curl -s https://api.github.com/repos/sthetix/HATS/releases/latest \
    | grep -oE '"browser_download_url": "[^"]+\.zip"' \
    | head -1 | cut -d'"' -f4)
curl -L -o hats.zip "$HATS_URL"
mkdir -p sd_root
unzip -q hats.zip -d sd_root

# 2. Drop the recover_pin.te script into the path TegraExplorer reads
#    (HATS puts it at sd:/scripts/).
git clone --depth 1 https://github.com/Creased/Parental-PIN-RCM
mkdir -p sd_root/scripts
cp Parental-PIN-RCM/recover_pin.te sd_root/scripts/

# 3. Bake everything into a FAT32 image.
python3 make_sd.py --src ./sd_root --out sd.img --size-mb 512
```

HATS already ships `TegraExplorer.bin` under `bootloader/payloads/`, so no
extra payload download is needed.

### Demo: PIN recovery

The screenshot below shows a full parental-PIN recovery run inside the
emulator. Setup:

- `sd.img` was built from a HATS-by-sthetix archive (extracted, then packaged
  with `make_sd.py`).
- The `recover_pin.te` script under `scripts/` on that SD comes
  from [Creased/Parental-PIN-RCM](https://github.com/Creased/Parental-PIN-RCM).
- `backup/BOOT0` and `backup/rawnand.bin.NN` are an eMMC dump produced by
  Hekate (Tools, Backup eMMC).
- `backup/prod.keys` is the keyfile produced by running Lockpick_RCM on the
  same console.

Boot Hekate, then chain-load TegraExplorer from the SD and run the script:

```bash
./rcm_emu ./hekate_ctcaer_6.5.2.bin \
    --sd         ./sd.img \
    --boot0      ./backup/BOOT0 \
    --rawnand    ./backup/rawnand.bin \
    --prod-keys  ./backup/prod.keys
```

In the Nyx GUI: Tools, Launch payload, pick `TegraExplorer.bin`. From the TE
main menu: Scripts, `recover_pin.te`, Recover from sysmmc. The PIN appears in
green:

![PIN recovery demo](img/pin_recovery_demo.png)

### Running without arguments

Starting the emulator with no payload opens a small window that takes a
dropped `.bin`, or press **O** for the system file dialog (zenity or kdialog
on Linux). Dragging a payload onto the executable itself still works and
skips the picker - it arrives as `argv[1]`.

### Build (Windows)

Cross-compiled from Linux in a container, because neither dependency has a
MinGW package: SDL2 ships a devel tarball and unicorn has to be compiled.

```sh
docker build -f Dockerfile.windows -t rcm_emu_win .
docker run --rm -v "$PWD:/work" rcm_emu_win     # produces rcm_emu.exe
```

The result is statically linked - one `rcm_emu.exe` with no DLLs beside it.
Audio goes to WASAPI on Windows and ALSA/PulseAudio on Linux; SDL picks the
backend. `RCM_EMU_NO_AUDIO=1` disables host audio and still writes each
completed capture to `last_audio.wav`.

## Device DMA and the Tegra SMMU

XUSB, SD, eMMC, PCIe, VIC, display and ADSP use physical addresses after reset.
A guest can enable
the Tegra system MMU through the [memory controller](DESIGN.md#device-dma-and-the-tegra-smmu)
to give each device its own address space. Unicorn continues to run the BPMP
and A57s with their existing memory maps. USB2 uses checked physical DMA.

On a rejected request, look for `[dma]` in the log. The guest can read the
client, direction and fault address from `MC_ERR_STATUS` and `MC_ERR_ADR`.
XUSB leaves the transfer pending. SDMMC reports a data or descriptor error.
The Wi-Fi driver can repair the mapping and ring the doorbell again.
VIC leaves the target untouched on a failed transfer. A scanout fault hides
the affected window until the guest fixes the mapping. The memory controller
can signal faults through GIC interrupt 109.

## LP0 sleep and wake

Set `PMC_SCRATCH0` bit 0, put the aligned ARM warmboot entry in
`PMC_SCRATCH1`, enable `PMC_WAKE2_MASK` bit 19 and set `PMC_DPD_ENABLE` bit 0.
The next Power press wakes the BPMP. A key held on entry must be released
and pressed again. The script clock keeps advancing during sleep.

The emulator has no BootROM. It enters a guest-provided ARM stub directly
in retained IRAM or DRAM. The [LP0 test](tests/lp0/payload.c) illustrates
the handoff. See [retained state](DESIGN.md#lp0-retention) for the reset
boundary and device limitations.

## Tracking RAM writes

Set `RCM_EMU_TRACK_WRITES=1` to track 4 KiB pages written by the Unicorn
engines, DMA and direct device writes. An unchanged panel can then skip its
byte comparison, and CPU0 can skip checking unchanged code pages. The final
`[writes]` line counts clean and dirty panel frames. Tracking costs about
4 MiB of metadata plus a hook on guest stores. It is off by default because
the hook can cost more than comparing a frame for write-heavy guests.

Translated panels always revalidate their page mappings. With tracking off,
the compositor compares mapped pages directly and only copies changed bytes.

## Headless Maxwell copies

The GM20B model runs GPFIFO command buffers on both Erista and Mariko.
A guest can bind a channel, map its buffers through GPU page tables, issue
a linear or pitched copy, release a semaphore and increment host1x
syncpoints. Writes to GP_PUT execute synchronously. A failed entry leaves
GP_GET at that entry so the driver can repair the mapping and ring the
same doorbell again.

This covers the copy engine. Shader execution, 3D rendering, firmware
boot and asynchronous scheduling are outside this model. See the
[channel interface](DESIGN.md#maxwell-channels) and [guest](tests/gpu/payload.c).

## Offline BCM4356 Wi-Fi

With `--wifi-radio healthy` (the default), a CPU0 driver can discover one
synthetic open access point named **RCM-Offline** on channel 6. After joining,
the guest can post an Ethernet frame and receive the same bytes back through
its RX ring. This stays inside the emulator. No firmware image, host Wi-Fi
adapter or network connection is needed.

Use `make test-wifi` to run the [example driver](tests/wifi/cpu0.c) on Erista
and Mariko. The driver discovers the BARs, boots the simulated controller
and checks both legacy PCI interrupts and MSI. `--wifi-radio faulty` keeps
PCI configuration available while the radio returns all ones. With
`--wifi-radio absent` the link stays down. The
[device model](DESIGN.md#bcm4356-wi-fi) implements a subset of Broadcom's
host protocol. It does not execute vendor firmware or connect to a real AP.

## BPMP interrupts and watchdogs

The ARM32 BPMP can wait for an interrupt with `STOP_UNTIL_IRQ`, or select
`HALT_LIC_IRQ` alongside a timed `WAITEVENT`. An enabled interrupt can wake
the BPMP even when the ARM IRQ mask is set. With the mask clear, Unicorn
enters the handler at `EVP_COP_IRQ_VECTOR` on a block boundary. The guest
can return to either ARM or Thumb code.

The legacy controller routes TMR0–9, watchdog interrupts and the active-low
**VOL+** input on PX6. Use the Up arrow or `--input-script "30 VOL_UP 50"`
to press VOL+ for 50 ms starting at 30 ms of guest time. Acknowledging an
edge consumes it. A held active level immediately raises the interrupt again.

WDT0–4 count guest timer pulses. A system or PMC reset on the fourth expiry
restarts the payload with `PMC_RST_STATUS` set to `1`. The usual warm-reset
rules apply, including retention of `SCRATCH0` and storage overlays. FIQ
delivery and individual core resets from watchdogs are outside this model.

## CCPLEX CPU0

A payload can boot the first Cortex-A57 exactly as bdk's `ccplex_boot_cpu0()`
does - CPU rail, PLLX, CCLK, the CRAIL/C0NC/CE0 partitions, RAM repair, the
AArch64 vector in `SB_AA64_RESET_LOW/HIGH`, then `RST_CPUG_CMPLX_CLR` - and the
emulator runs it: AArch64, entered at EL3 with the MMU off at the vector,
sharing IRAM, DRAM and every peripheral with the BPMP, in lockstep with it on
the emulated clock. Output is prefixed `[ccplex]`:

```
[ccplex] CPU0 released: AArch64 EL3, MMU off, entry 0xA0000000 (boot #1)
[pcie] root port 1: link UP, gen1 x1 (healthy WLAN)
[uartB]   CPU0          : ran to completion (hb=613)
[uartB]   AFI (CPU)     : cfg=00103025 witness=A5A50000 -> APERTURE LIVE
[uartB]   RP1 link      : UP, DL active (LNKSTA=3011 gen1 x1)
[uartB]   EP config     : 14E4:43EC Broadcom BCM/CYW4356 WLAN
[uartB]   Result        : WLAN core enumerated on the PCIe bus
[ccplex] CPU0 stopped (held in reset) after 19402985 instructions, 4846717 bus accesses
```

A release with something missing does not run the core - silicon would not -
and says what was missing, e.g. `[ccplex] CPU0 released from reset but cannot
run: CPU rail off (MAX77621 VOUT_EN / MAX77620 GPIO5 EN pin)`. PCIe and
MSELECT answer CCPLEX masters. The BPMP reads all ones from them, as measured on
real consoles. Details in [DESIGN.md](DESIGN.md#ccplex-cpu0).

### Starting the other A57s

An AArch64 guest can use PSCI `CPU_ON` over SMC to start cores 1–3 at
EL1h with the supplied context in x0. Each core has its own generic timers,
GIC CPU interface and private interrupts. The four engines share RAM and
take turns in core order. `CPU_OFF` parks the caller and `AFFINITY_INFO`
reports whether a core is online. [The atomics test](tests/atomics/cpu0.S)
checks a write that restores the original value and 1,024 shared increments.

### Audio processor

The ADSP runs ARM code on a separate Unicorn Cortex-A9. The
[ADSP test](tests/adsp/payload.c) programs the reset vector, exchanges
messages with the BPMP and handles a mailbox interrupt. It also boots with
the APE SMMU enabled and verifies that a denied write stops the ADSP.
The Tegra audio DMA controller delivers period interrupts through the same
APE interrupt controller. It can play packed stereo S16_LE through an
ADMAIF channel routed directly to I²S1. PCM input, other sample formats,
audio effects and full ADSP firmware are outside this model.

### Booting Linux on CPU0

`linux/` boots an arm64 kernel Image, switchroot's L4T 4.9 for instance, the
way a bootloader would hand over to it:

```bash
linux/build.sh                                  # linux/boot.bin (arm-none-eabi + aarch64 gcc)
linux/mkdtb.sh tegra210-odin.dtb odin-emu.dtb   # console on UART-B, one CPU
linux/run.sh Image odin-emu.dtb boot.log 120
```

`--load FILE@ADDR` places the Image at 0x80080000 and the device tree at
0x83000000 before the payload starts; `linux/boot.bin` sets the clocks and
the CPU rail, releases CPU0 into `linux/shim.S`, which drops to EL1 with the
device tree in x0, and halts the BPMP. For the kernel, CPU0 has a GIC-400
(distributor and CPU interface), the generic timer counting emulated time
at 19.2 MHz, interrupts taken at block boundaries, BRK and undefined
instructions taken to its own vectors (WARN and BUG), PSCI on SMC, WFI
sleeping to the next timer, TMR10..13 as clock event timers, and every
unmodelled page of the peripheral band mapped as plain registers on first
access. The clock controller's registers read their TRM reset values until
written ([t210/car_reset.h](t210/car_reset.h)), since the kernel's clock
driver walks hundreds of them. `RCM_EMU_CPU0_PROFILE=1` prints where CPU0 is
once a second of real time, to tell a hung kernel from a slow one.
The BPMP handoff selects a 204 MHz EMC clock for display bandwidth.
The device tree assigns UART-B to the 8250 driver as `ttyS1`. This lets
Linux release the early console before freeing its initialization code.
The right Joy-Con normally uses those pins, so leave it detached. Without an
initramfs, the local test kernel's no-root patch parks PID 1 after init.
An unmodified kernel needs a root filesystem or an initramfs.

### Linux userspace and multicore boot

The [Linux smoke test](tests/linux/run.sh) takes a local arm64 kernel
`Image` and the original Odin DTB. It requires Unicorn 2.1 with CPU MMU
support (tested with 2.1.3), both cross compilers, Python 3, `dtc` and
`fdtput`. These external kernel files are optional for `make test`.

```sh
sh tests/linux/run.sh ./rcm_emu Image tegra210-odin.dtb 2g
sh tests/linux/run.sh ./rcm_emu Image tegra210-odin.dtb 4g
sh tests/linux/run.sh ./rcm_emu Image tegra210-odin.dtb smp
sh tests/linux/run.sh ./rcm_emu Image tegra210-odin.dtb panel
PCM=1 sh tests/linux/run.sh ./rcm_emu Image tegra210-odin.dtb 2g
```

`2g` and `4g` use one A57. `smp` uses four A57s and 4 GiB. Each run checks
the memory size and CPU count Linux reports. A small static [PID 1](tests/linux/init.c)
runs `uname` and `cat /etc/issue` from `/etc/rc`, then accepts `help` through
`/dev/console`. The test stops after receiving the reply on UART-B. See
`tests/linux/out_*.log` for the boot logs.

The `panel` profile adds a framebuffer test to the 2 GiB boot. PID 1
maps `/dev/fb0`, paints four quadrants and presents the frame. The runner
checks all 921,600 pixels in the emulator's panel capture. The same `fb`
command is available from the live serial console.

`PCM=1` adds a playback check to any profile. The `pcm` command configures the
Odin speaker mixer, writes three periods of 48 kHz stereo samples to ALSA, and
waits for the stream to drain. The runner compares each of the 3,072 frames
with the samples in `last_audio.wav` and checks any trailing padding for
silence. You can also run `pcm` from the live serial console.

For a live console, build the same initramfs and open the UART window
with `C`. Select UART-B and send `help` followed by a carriage return.

```sh
sh linux/build.sh
sh tests/linux/build.sh
sh linux/mkdtb.sh tegra210-odin.dtb linux/odin-smp.dtb tests/linux/initramfs.cpio smp
./rcm_emu linux/boot.bin --oem erista --dock nintendo --dram 4G --joycon none \
    --load Image@0x80080000 --load linux/odin-smp.dtb@0x83000000 \
    --load tests/linux/initramfs.cpio@0x88000000
```

L4T 4.9.140 exposes the built-in panel through fbdev, reports touch input
through the touchscreen driver, and plays PCM through the ALC5639 sound card.
Desktop acceleration and distribution root filesystems remain unverified.

### AArch64 exception delivery

On Unicorn 2.1.3, `SVC` from EL0 enters the lower-EL synchronous vector at
`VBAR_EL1 + 0x400` and resumes after the system call. An IRQ from EL0
enters at `+0x480`. The emulator saves the user stack and selects SP_EL1.
The guest handler returns to user mode with `ERET`. The [EL0 guest](tests/el0/cpu0.S)
checks both paths and recovers from unmapped data and instruction accesses.
Unicorn 2.0 lacks the translation flag update needed for EL0 exception entry.

On Unicorn 2.1, a verified translation or write-permission fault enters the
EL1h synchronous vector. The guest can repair the mapping and retry at ELR,
or supply a fixup address. The stock engine exposes the PC before exception
entry but leaves FAR and ESR unchanged. RCM decodes aligned integer loads
and stores with immediate offsets, including LDP and STP, plus LDXR and
LDAXR. It checks the guest's 4 KiB stage-1 tables for the faulting address.
An ambiguous fault stops the CPU. A valid translation
to an unbacked physical address remains a separate bus error.

The optional [Unicorn 2.1.3 patch](linux/unicorn-2.1.3.patch) exposes the
pending fault address and syndrome directly to the interrupt hook. This also
covers instructions outside the stock decoder. To try it from the RCM root
with a local Unicorn source checkout in `$UNICORN_SRC`, use a separate build
and install prefix. Rebuild RCM when switching libraries.

```bash
d=$(mktemp -d)
mkdir "$d/src"
git -C "$UNICORN_SRC" archive 803fe5a47770360d1942de72600d3b295b521e31 | tar -xf - -C "$d/src"
git -C "$d/src" apply "$PWD/linux/unicorn-2.1.3.patch"
cmake -S "$d/src" -B "$d/build" -DCMAKE_BUILD_TYPE=Release \
    -DUNICORN_ARCH='arm;aarch64' -DBUILD_SHARED_LIBS=OFF -DUNICORN_BUILD_TESTS=OFF \
    -DUNICORN_INSTALL=ON -DCMAKE_INSTALL_PREFIX="$d/prefix"
cmake --build "$d/build" --parallel && cmake --install "$d/build"
make clean
make UNICORN_DIR="$d/prefix" test-mmufault
```

## Tests

```bash
make test                                   # All suites below (arm-none-eabi-gcc, AArch64 GCC, Python 3)
make test-mmufault                          # CPU0 aborts with the MMU enabled (Unicorn 2.1+)
make test-el0                               # AArch64 SVC, stack switching, IRQs and faults (Unicorn 2.1+)
make test-gpu                               # GMMU, GPFIFO copies and syncpoints on both SoCs
make test-writes                            # Compare nine snapshots with write tracking off and on
make test-lp0                               # Power wake, retention, masked and invalid resume cases
make test-smp                               # Four A57s, PSCI, SGIs and private timer interrupts
make test-adsp                              # A9 reset, clock gating, mailbox IRQs and APE SMMU
make test-i2c                               # Packet FIFO, masked interrupts and missing slaves
make test-tmr                               # TMR10–13 clock rate, acknowledgement and periodic reload
make test-dma                               # DMA bus, translated SDMMC and the USB suite
make test-wifi                              # Offline BCM4356 host tests and AArch64 guest
make test-bpmp                              # Interrupt controller, ARM/Thumb returns, FLOW waits and watchdog resets
make test-storage                           # Host block image tests and SDMMC guest on disposable media
make test-display                           # Scanout, timing, color and translated VIC/DC frames
tests/hwtest/build.sh build-hwtest          # build hwtest-rcm (+ gcc-aarch64-linux-gnu)
tests/hwtest/run.sh ./rcm_emu build-hwtest/hwtest-rcm/build/hwtest.bin
```

The test runners start the emulator in temporary directories, so nearby
`rcm_emu.ini` and `sd.img` files stay out of the tests. The emulator and guest
paths are resolved before changing directories. Use absolute paths for any
additional input files. Logs stay under `tests/`.

- **[BPMP](tests/bpmp/)** checks source masking, edge and level interrupts,
  timed and IRQ wake selection, ARM and Thumb exception return, and watchdog
  service and expiry while running or asleep.
- **CPU0** checks power and clock gating, reset, WFE, fault injection, EL1
  exceptions and timer interrupts. The stock kernel guest also tests PSCI.
  On Unicorn 2.1+, the MMU tests verify two exact retries, a null-address
  exclusive load with a fixup, and a stop on an unbacked physical read.
  The portable variant assigns PPI 27 to Group 1 and sets the priority mask
  at EL3 so it can test the timer without EL3 firmware.
- **SE and USB** check crypto vectors, USB mass storage (including SD overlay
  readback), HID and NBD.
- **[DMA](tests/dma/)** checks physical bounds, page and section mappings,
  permissions, fault registers and separate SDMMC address spaces. The
  [Mariko guests](tests/usb/payload.c) exercise 34-bit XUSB addresses,
  noncontiguous pages, failed data and completion writes, a retry after
  remapping, and baseline disk checksums with translation disabled.
- **[Storage](tests/storage/)** checks image selection, partition bounds,
  large offsets, split transfers, partial DMA writes and guest resets.
  SHA-256 checks cover both disposable and direct writes to generated images.
- **[Wi-Fi](tests/wifi/)** checks radio modes, PCIe layout, ring wrap,
  interrupt acknowledgement, resets, AFI translation and recovery from a
  denied response page. The host tests also cover delayed replies, malformed
  descriptors, flow flush and delete, event filtering and scan data.
- **Display** compares all pixels of six stock frames, six with explicit
  display startup and VIC configuration, and two with CPU-written tiled
  input. Portable cases 3–5 also check raw VIC output before scanout.
  The [controller guests](tests/display/p2.c) check interrupt routing,
  syncpoints, configuration loads and seven consecutive captures with
  palette, matrix, background and blending changes.
- **[Wired Joy-Cons](tests/joycon/)** tests the serial protocol, GPIO,
  loopback, controller input, disconnects and UART console ownership in an
  ARM guest. A host test checks the exact timing of delayed replies and
  unplugging one side during a transfer.

The separate hwtest sweep checks the CPU0-driven Wi-Fi probe and other
hardware diagnostics. It waits up to 9.5 seconds of guest time for UART-B
to print `[boot] launcher enter`, then presses Power 500 ms later. With no
marker it presses Power at 10 seconds. Set `HWTEST_INPUT="3000 P"` to force
the original timing. Leave the right Joy-Con detached for UART-B diagnostics.

### Comparing portable guests

The portable variants use the same test patterns and assertions as the stock
ones. To check a QMP P6 capture of `tests/display/payload_cpu_4.bin`, run
`python3 tests/display/check.py 4 frame.ppm`. On the
[tegra_slopemu reference revision](https://github.com/alula/tegra_slopemu/tree/324cc32a16899d700e7e5e66bf3660f88b1cc398),
the comparison found differences in the stopped CPU clock, the stock PSCI
call and portable display cases 3, 4 and 6. The VIC round trip in case 5
matched, but its CPU-written input variant differed. Keep the CPU-generated
inputs and direct output checks independent so matching read and write errors
cannot hide each other. RCM runs every case under Unicorn.

## Display timing and color

The panel (head A) and dock TV (head B) have independent 60 Hz guest
clocks. The host can present at a different rate. Use the diagnostic
flag when testing a display driver, for example

```bash
./rcm_emu payload.bin --display-diagnostics --input-script "1000 SNAP first.rgba, +0 SNAP second.rgba"
```

The two captures come from successive panel frames. Each file contains
BGRA pixels and has a companion `.meta` with the width and height. The
boot framebuffer supplies frames until the guest writes `DISPLAY_COMMAND`.
An explicit STOP holds pending captures until scanout resumes.

- **Compatibility.** By default, head A always reports frame end and
  vertical blank to polling payloads. `--display-diagnostics` exposes its
  actual interrupt status and warns once per reset about legacy scanout
  before head enable, zero active dimensions or a VIC compose without
  a successful configuration load. Head B always reports timed status.
  Staging a window during explicit STOP is allowed.
- **Timing.** Continuous mode counts every elapsed frame, including
  frames crossed during a guest sleep. Non-continuous mode arms one
  frame on entry. The first `NC_HOST_TRIG` can start that same frame,
  and subsequent strobes request one frame each. `INT_ENABLE` selects
  which events latch. A set `INT_MASK` bit passes its event to the GIC
  (SPI 73 for A, 74 for B). Write ones to `INT_STATUS` to acknowledge.
  Enabled host1x VSYNC syncpoints count frames independently of the mask.
- **VIC.** Writing bit 2 of `VIC_BL_CONFIG` latches the configuration
  at `VIC_SC_PRAMBASE`. Changing the structure in RAM requires a new
  load to take effect. For compatibility, programming the base without
  issuing a load reads the structure at compose time.
- **Color.** Each head blends windows over its own background, then
  applies LUT1, a signed 3×3 color matrix and LUT2 if the CMU is enabled.
  Palette writes refresh the panel even when the framebuffer is unchanged.
  TV output still requires a trained dock link. The model uses a fixed
  refresh rate and immediate CMU control and table reads. It does not
  simulate pixel-clock dividers, dithering or table-access contention.

The [timing](t210/dc_timing.cpp) and [color](t210/dc_color.cpp) models
use the existing Unicorn MMIO bus. The
[upstream display controller](https://github.com/alula/tegra_slopemu/blob/324cc32a16899d700e7e5e66bf3660f88b1cc398/hw/arm/tegra2/ahb/host1x/modules/dc/dc.c)
and [VIC configuration trigger](https://github.com/alula/tegra_slopemu/blob/324cc32a16899d700e7e5e66bf3660f88b1cc398/hw/arm/tegra2/ahb/host1x/modules/gr2d/gr2d_module.c)
are comparison references.

## Mounting a gadget's disk

`--usb-host nbd` turns the emulated PC into a bridge: when a mass storage
gadget attaches - Nyx's SD card, eMMC or emuMMC under USB tools - the PC
locks the medium (PREVENT MEDIUM REMOVAL, so Nyx will not unload it from its
side) and serves it with the NBD protocol on 127.0.0.1, port 10809 or the one
given as `nbd:<port>`. Every NBD read, write and flush becomes SCSI
commands to the gadget, so what reaches the SD image goes through bdk's UMS
code as it would from a real PC. A write-protected disk (Nyx's eMMC in its
default read-only mode) is exported read-only.

```sh
./rcm_emu hekate.bin --sd sd.img --usb-host nbd
# in Nyx: Tools > USB Tools > SD Card, then on the host:
sudo modprobe nbd max_part=8
sudo nbd-client 127.0.0.1 10809 /dev/nbd0 -b 512
sudo mount /dev/nbd0p1 /mnt        # ... use it ...
sudo umount /mnt && sudo nbd-client -d /dev/nbd0   # the disk is ejected
```

Without root, `qemu-img convert nbd://127.0.0.1:10809 copy.img` takes a
copy, `qemu-io nbd://127.0.0.1:10809` reads and writes sectors, and
`nbdfuse` exposes the disk as a file. The session ends when the client
disconnects: the PC allows removal and ejects, and Nyx reports "Disk
ejected". The port only listens while a disk is being served. In the config
window, the USB device mode section has the same switch and port.

## Live hardware tweaks

Press `M` in the main window to open a second window that exposes the values
the payload reads from the emulated chips. Edits apply on the next register
read, with no restart and no recompile. Use it to exercise payload code that
branches on hardware state (low-battery warnings, thermal throttling, charger
detect, SD eject, OEM-specific PMIC forks, and similar) without needing the
state to occur on real hardware.

![Live hardware-config window](img/config_menu.png)

What's tweakable, grouped by chip:

| Chip                    | Bus / addr      | Tweakable                                                                                       |
| ----------------------- | --------------- | ----------------------------------------------------------------------------------------------- |
| **MAX17050** fuel gauge | I2C\_1 @ 0x36   | SOC %, VCELL, OCV, Temp, Current, RepCap, FullCAP, DesignCap, V\_empty, Min/Max volt, Age, Cycles |
| **TMP451** thermal      | I2C\_1 @ 0x4C   | SoC die temp, PCB temp                                                                          |
| **BQ24193** charger     | I2C\_1 @ 0x6B   | VBUS, charge state, power-good, input current/voltage limit, system min, fast-charge current, charge voltage limit, thermal regulation |
| **BM92T36** USB-PD      | I2C\_1 @ 0x18   | Cable-inserted, PDO voltage, PDO amperage                                                       |
| **MAX77620** main PMIC  | I2C\_5 @ 0x3C   | OTP (Erista / Mariko), silicon revision                                                         |
| **MAX77621** CPU/GPU PMIC | I2C\_5 @ 0x1B | Chip ID                                                                                         |
| **Tegra fuses**         | FUSE 0x7000F800 | 30+ fuse offsets: PRODUCTION/SKU/IDDQ/SPEEDO, OPT_FT/CP_REV, RESERVED_SW, RESERVED_ODM0..ODM7 (incl. anti-downgrade presets for HOS 13.2.1 / 22.0.0), VENDOR/FAB/LOT/WAFER, GPU_IDDQ, PK0..7, SBK + DK |
| **DRAM modules**        | EMC 0xEC (MR5-8)| Vendor (MR5), Rev ID 1/2 (MR6/MR7), per-die density (MR8 5:2)                                   |
| **GPIO**                | Port Z bit 1    | SD card insert / eject                                                                          |
| **Display**             | EmuState        | Backlight, rotation override                                                                    |
| **Emulation**           | EmuState        | Pause / resume, button visualization                                                            |

A few example tweaks:

- Drag SOC % down to 5%. The Hekate "low battery" branch fires.
- Drop SoC temp to 95 °C. The thermal-throttle path triggers.
- Toggle VBUS to None and Power good off. Hekate flips to the "no charger"
  state.
- Set Charge voltage limit to 4096 mV. The Battery Info screen reflects it
  on the next poll.
- Toggle SD card inserted off mid-boot. The SD-detect path sees no card,
  which is useful for testing failure handling.
- Switch PMIC OTP to Mariko (0x53). The OEM-detection branch prints
  "Mariko OTP" instead of "Erista OTP".

The full layout (sliders, combos, hex inputs for fuses) lives in
[display/config_window.cpp](display/config_window.cpp). Encoding logic that
maps each user-facing decoded value back to the chip's raw register format
is in [t210/mmio.cpp](t210/mmio.cpp). Each encoder mirrors a corresponding
`*_get_property()` formula in the Hekate `bdk/power/` tree.

## Wired Joy-Cons

Both rails start detached. Use `--joycon left`, `right`, `both` or `none`,
or open **M → Wired Joy-Cons** to attach controllers, hold buttons, move
sticks and set battery levels. The controls are session-local. The left
rail uses UART-C and PE6, the right uses UART-B and PH6. Both detect lines
are active low. An attached controller owns its UART until detached. This
disables console injection on that port and hides its binary traffic.
UART-D still serves Bluetooth.

```bash
./rcm_emu payload.bin --joycon both --input-script "8000 JC R B ON, +180 JC R B OFF"
```

In an input script, `JC L` or `JC R` selects the controller. Changes take
effect at the scheduled time and last until another event or UI edit.

| Action | Example | Values |
|---|---|---|
| Attach or unplug | `0 JC L ATTACH` | `ATTACH`, `DETACH` |
| Hold or release | `+200 JC R A OFF` | Button name followed by `ON` or `OFF` |
| Stick | `+0 JC L STICK 2048 2048` | X and Y from 0 to 4095, centered at 2048, positive Y up |
| Battery | `+0 JC R BATTERY 3` | 0 empty through 4 full |

Both sides have `SL` and `SR`. The left also has `UP DOWN LEFT RIGHT L ZL MINUS LSTICK CAPTURE`.
The right also has `A B X Y R ZR PLUS RSTICK HOME`. See the
[Nyx navigation script](tests/joycon/nyx.txt) for a longer example.

The model provides synthetic factory calibration, colors and controller
identity. Motion samples represent a stationary pad. Rumble commands are
acknowledged without driving a motor. The
[rail protocol reference](https://github.com/alula/tegra_slopemu/blob/324cc32a16899d700e7e5e66bf3660f88b1cc398/hw/arm/tegra2/joycon/joycon.c)
and Hekate's wired driver informed the [local implementation](t210/joycon_rail.cpp).

## UART console

Press `C` in the main window to open a third SDL window that exposes the
Tegra UART block. It lets you:

- Pick which port (UART_A..UART_E) to inspect from a combo box. The TX
  history pane scrolls through printable console output.
- Type bytes into the input line and "Send" them; they land in the
  emulator's RX FIFO so the next CPU-side `uart_recv()` returns them.
  Useful for paged probes that ask the user for input over UART (e.g.
  hwtest's pager keys `n` / `p` / `r` / `s` / `q` and the CR / LF
  shortcut buttons next to the input field).

Implementation in [display/console_window.cpp](display/console_window.cpp).
Per-port TX log + RX FIFO storage lives in
[emu_state.h](emu_state.h)::EmuState. Both the CPU emulation and ImGui
rendering run on the main thread between SDL polls, so no locking is
needed.

The script event `0 WAIT_UART 9500 [boot] launcher enter, +500 P` pauses
the script clock for a UART-B text marker or the timeout in milliseconds
(1–65535). Subsequent times include that pause. While the right controller
is attached, `UART` and `UARTFILE` log a warning and skip injection.

## Controls

| Key            | Switch button / action          |
| -------------- | ------------------------------- |
| `↑` / `↓`      | VOL+ / VOL–                     |
| `Enter`        | POWER                           |
| Mouse click    | Touch (Nyx, TE menus)           |
| `M`            | Open / close hardware-config window (see [Live hardware tweaks](#live-hardware-tweaks)) |
| `C`            | Open / close UART console window (see [UART console](#uart-console)) |
| `R`            | Soft reboot                     |
| `P`            | Pause or resume emulation       |
| `Ctrl+R` / `Ctrl+Shift+R` | Cycle display rotation CW / CCW |
| `S`            | Cycle swizzle override          |
| `Esc`          | Quit                            |

## Command-line flags

| Flag                  | Argument      | Purpose                                                   |
| --------------------- | ------------- | --------------------------------------------------------- |
| `--sd`                | `sd.img`      | Back the SD card (SDMMC1) with this raw FAT32 image. Without it (and with no `sd.img` in the working directory) the slot is empty. |
| `--joycon`            | `none`, `left`, `right`, `both` | Attach wired controllers at startup. Defaults to `none`. |
| `--display-diagnostics` | None | Enable [display setup warnings and timed head A status](#display-timing-and-color). |
| `--boot0`             | `BOOT0`       | eMMC BOOT0 partition file (SDMMC4).                       |
| `--boot1`             | `BOOT1`       | eMMC BOOT1 partition file (SDMMC4). |
| `--rawnand`           | `rawnand.bin` | A raw GPP file or split dump prefix (`.00`, `.01`, …). |
| `--emmc`              | `emmc.img`    | A [combined raw image](#emmc-images-and-disposable-writes) containing BOOT0, BOOT1 and the GPP. |
| `--overlay`           | None          | Keep SD and eMMC writes in RAM until exit. Default writes go to the mounted files. |
| `--prod-keys`         | `prod.keys`   | Override BIS keys from a Lockpick-style key file.         |
| `--oem`               | `erista` \| `mariko` | Switch SoC generation. Drives `APB_MISC_GP_HIDREV` so Hekate's `h_cfg.t210b01` matches and pkg1 identification skips the right OEM header. Default `erista`. |
| `--bt-radio`          | `healthy` \| `faulty` \| `absent` | Broadcom CYW4356 behaviour on UART-D. `healthy` powers up on the `BT_REG_ON` edge, holds `BT_HOST_WAKE` high, asserts `RTS_N` and answers HCI; `faulty` reproduces the 2110-1118 console (module fitted, never leaves POR); `absent` additionally leaves `BT_UART_RXD` in a break condition. Overrides `[bluetooth] radio` in the ini. Default `healthy`. |
| `--wifi-radio`        | `healthy` \| `faulty` \| `absent` | The WLAN half of the same CYW4356: a PCI Express endpoint on root port 1, reachable only from CPU0 (the BPMP reads all ones, as on silicon). `healthy` trains the link, enumerates as `14E4:43EC` and answers a ChipCommon ChipID read with `0x4356`; `faulty` still trains and enumerates but reads all ones on the backplane (live PCIe front-end, dead radio die); `absent` never leaves detect. The model also enforces the datasheet's power-up ordering, so a payload that releases PERST# too early gets a link that stays down and a `[pcie]` line naming the reason. Overrides `[wifi] radio` in the ini. Default `healthy`. |
| `--fault`             | `NAME[,NAME…]` \| `list` | Break a chip or a rail; repeatable. A **chip** fault (`max77812`, `max77621_cpu`, `max77621_gpu`, `bq24193`, `max17050`, `tmp451`, `bm92t36`) makes the part NAK its I2C address, refuse writes and take every rail it supplies down with it. A **rail** fault (`vdd_cpu`) leaves the regulator answering and reading back as enabled while its output never comes up, so only what the rail feeds notices: the CPU RAM repair never completes and CPU0 cannot run. `list` prints the names and exits. Faults survive a payload reboot, like the hardware they model, and add to `[faults]` in the ini (`NAME=dead`). See [DESIGN.md](DESIGN.md#fault-injection). |
| `--usb-host`          | `nbd[:port]` (optional) | A PC on the USB-C port. It enumerates whatever USB gadget the payload brings up; a mass storage disk is read back (checked against the SD image), its last 8 sectors are written back unchanged and read again unless it is write-protected, and it is ejected; HID reports are polled. With `nbd` the disk is served over NBD on 127.0.0.1 (port 10809 by default) until the client disconnects, then ejected - see [Mounting a gadget's disk](#mounting-a-gadgets-disk). Logged as `[usb-host]`; `RCM_USB_TRACE=1` traces every transfer. Overrides `[usb] host` and `[usb] nbd_port` in the ini. |
| `--dram`              | `2G`, `4G` | Defaults to 2 GiB at 0x80000000. With 4G, the A57s and DMA devices also share 2 GiB at 0x100000000. The BPMP retains its 32-bit address space. |
| `--load`              | `FILE@ADDR`   | Place a file anywhere in configured DRAM before boot. Repeat for multiple files. See [Booting Linux on CPU0](#booting-linux-on-cpu0). |
| `--dock`              | `nintendo` \| `thirdparty` \| `charger` \| `none`, `:notv` | What is on the USB-C port, behind the BM92T36: a Nintendo dock (057E:2003, 15 V, Nintendo's alt mode, DisplayPort on pin D), a third-party adapter (Fresco Logic 1D5C:7102, four power profiles, the DisplayPort SVID) or the Nintendo charger (057E:2004, no video). A dock's DisplayPort-to-HDMI converter answers on DPAUX1 (DPCD 1.2, the TV's EDID over I2C-over-AUX), and SOR1 judges link training lane by lane against the board's wiring; once trained, head B's frames show in a TV window. `:notv` leaves the dock's HDMI empty. `RCM_EMU_TV_SNAP=file` saves the TV picture, `RCM_EMU_DPTRACE=file` traces DPAUX1 and SOR1. Overrides `[dock] kind` and `[dock] tv` in the ini. Default `none`. |
| `--input-script`      | file or spec  | `<ms> P\|U\|D [hold_ms]` presses POWER / VOL+ / VOL-, `<ms> TAP <x> <y> [hold_ms]` taps the touchscreen at (x, y) in the 1280x720 picture, and `<ms> SNAP <file>` queues a capture of the next guest panel frame. Use `+N` to schedule an event N ms after the previous one. Separate events with commas, semicolons or newlines. |
| `--auto-pin-recovery` | (none)        | Drive the Lockpick PIN-recovery menu without user input.  |
| `--auto-te-script`    | (none)        | Drive `recover_pin.te` in TegraExplorer without input.    |

## Repo layout

```mermaid
flowchart LR
    root["RCM-Emulator/"]
    root --> top["main.cpp<br/>emu_state.h<br/>Makefile<br/>Dockerfile<br/>README.md / DESIGN.md"]
    root --> t210["t210/<br/>(SoC peripheral models)"]
    root --> display["display/"]
    root --> linux["linux/<br/>kernel boot: boot.c, shim.S, run.sh"]
    root --> tests["tests/<br/>bpmp/, ccplex/, kernelcpu/, mmufault/, se/, usb/, dma/, gpu/, storage/, display/, joycon/, wifi/, hwtest/"]

    t210 --> mmio["mmio.{h,cpp}<br/>memory_map.h<br/>regcache.h, tegra_bl.h"]
    t210 --> dma["dma_bus.{h,cpp}<br/>Device DMA and Tegra SMMU"]
    t210 --> gpu["gpu, gpu_channel, gpu_memory<br/>Maxwell GPFIFO, DMA copy and GMMU"]
    t210 --> cpus["bpmp.{h,cpp} BPMP clock<br/>ccplex.{h,cpp} Four A57s<br/>gic.{h,cpp} GIC-400"]
    t210 --> audio["adsp.{h,cpp} Cortex-A9<br/>agic.{h,cpp} Mailbox interrupts"]
    t210 --> pcie["pcie.{h,cpp}<br/>root complex + CYW4356"]
    pcie --> wifi["bcm4356, bcm4356_msgbuf, bcm4356_wl<br/>chip memory, rings and offline Wi-Fi"]
    t210 --> se["se_engine.{h,cpp}<br/>AES-128, SHA-256, RSA, RNG"]
    t210 --> i2c["i2c3.{h,cpp}<br/>STMFTS / FTS4 touch"]
    t210 --> usb["usb.{h,cpp}<br/>USB device controllers + host PC"]
    t210 --> dock["dock.{h,cpp}<br/>BM92T36, the dock, DPAUX1, SOR1"]

    display --> sdl["sdl_display.{h,cpp}<br/>DC window scan-out<br/>+ SDL2"]
```

For implementation details, see [DESIGN.md](DESIGN.md).

## Limitations

- **Multicore execution.** The A57s run in bounded slices. A core switch
  clears exclusive reservations, so `STXR` may fail even when a sibling
  wrote to an unrelated address. Hardware cache coherence is approximate.
  An unhandled guest exception stops the affected core with a diagnostic.
- **Subset of MMIO (Memory-Mapped I/O).** Peripherals are modelled to the depth
  required by the payloads above. New payloads may exercise registers that fall
  through to the default catch-all and need handlers added.
- **Key derivation chain is partial.** The TSEC (Tegra Security Co-processor)
  firmware and the full master-key unwrapping flow are not faithfully emulated.
  `--prod-keys` is a pragmatic shortcut: when Lockpick writes a derived BIS
  (Boot Image Storage) key into a keyslot, the value from the user-supplied key
  file is substituted. The random number generator starts from a fixed
  seed, so runs repeat.
- **Single-threaded.** Both cores run in batches on the main thread between
  SDL event polls. That is also what keeps them deterministic.
- **The USB host drives mass storage and HID only.** A gadget of another
  class is enumerated and left configured. Over NBD, one client has the disk
  per session: when it disconnects - `nbdinfo` and `qemu-img info` do so as
  soon as they have their answer - the disk is ejected, as a PC ejects a
  disk it has unmounted.

## Acknowledgements

Heavy reliance on the work of:

- [Unicorn Engine](https://www.unicorn-engine.org/) for CPU emulation.
- [tegra_slopemu](https://github.com/alula/tegra_slopemu/tree/324cc32a16899d700e7e5e66bf3660f88b1cc398/hw/arm/tegra2/bcm4356)
  for the BCM4356 host protocol and shared memory layout.
- [Hekate / BDK](https://github.com/CTCaer/hekate) as peripheral and
  key-derivation reference.
- [Lockpick_RCM](https://github.com/shchmue/Lockpick_RCM) for keyslot
  semantics.
- [TegraExplorer](https://github.com/suchmememanyskill/TegraExplorer) for the
  `.te` script harness.
- TinyAES (kokke) for the AES-128 reference implementation.
