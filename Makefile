# RCM Payload Emulator
# ARM32 emulator for Switch RCM payloads using Unicorn Engine + SDL2

SRC_DIR = . t210 display
SRCS = $(foreach dir,$(SRC_DIR),$(wildcard $(dir)/*.cpp))

# Vendored Dear ImGui (see third_party/imgui/). Listed explicitly so we don't
# accidentally pick up imgui_demo.cpp etc. if they're added later.
IMGUI_DIR = third_party/imgui
IMGUI_SRCS = \
    $(IMGUI_DIR)/imgui.cpp \
    $(IMGUI_DIR)/imgui_draw.cpp \
    $(IMGUI_DIR)/imgui_tables.cpp \
    $(IMGUI_DIR)/imgui_widgets.cpp \
    $(IMGUI_DIR)/backends/imgui_impl_sdl2.cpp \
    $(IMGUI_DIR)/backends/imgui_impl_sdlrenderer2.cpp

SRCS += $(IMGUI_SRCS)
OBJS = $(SRCS:.cpp=.o)

OUTPUT = rcm_emu

CXX = g++
# -MMD -MP emits .d sidecar files with each .o so a header change forces a
# rebuild of every TU that includes it. Avoids stale-layout bugs when EmuState
# (or any other shared header) gains a new field.
CXXFLAGS = -Wall -g -O2 -std=c++17 -MMD -MP -I. -I$(IMGUI_DIR) -I$(IMGUI_DIR)/backends
LDFLAGS =
LIBS = -lunicorn -lSDL2 -lpthread

# UNICORN_DIR=<prefix>: build against a Unicorn installed there (statically)
# instead of the system one. Booting a kernel on CPU0 needs Unicorn 2.1 or
# later: 2.0.x checks guest accesses against its memory map by VIRTUAL
# address once the guest MMU is on, so every access through a kernel's
# TTBR1 mapping looks unmapped. Everything else works on either. Run
# `make clean` when switching, since the objects depend on its headers.
ifneq ($(strip $(UNICORN_DIR)),)
CXXFLAGS += -I$(UNICORN_DIR)/include
endif

# pkg-config for SDL2 if available
SDL2_CFLAGS := $(shell pkg-config --cflags sdl2 2>/dev/null)
SDL2_LIBS := $(shell pkg-config --libs sdl2 2>/dev/null)

ifneq ($(SDL2_CFLAGS),)
    CXXFLAGS += $(SDL2_CFLAGS)
    LIBS = -lunicorn $(SDL2_LIBS) -lpthread
endif

# After the SDL2 block above, which sets LIBS again.
ifneq ($(strip $(UNICORN_DIR)),)
LIBS := $(UNICORN_DIR)/lib/libunicorn.a $(if $(SDL2_LIBS),$(SDL2_LIBS),-lSDL2) -lpthread -lm
endif

# ---- Windows cross-build ---------------------------------------------------
#
# `make windows` builds rcm_emu.exe with the MinGW toolchain. Both deps come
# from the cross sysroot the container prepares (see Dockerfile.windows):
# SDL2 from its official MinGW devel tree, unicorn built from source.
#
# Statically linked on purpose. A .exe that needs libstdc++, libgcc, winpthread
# and SDL2.dll beside it is not something anyone wants to download from a
# release page, and SDL2 is linked static here too so there is exactly one
# file to ship.
#
# SDL on Windows renames main to SDL_main and supplies its own entry point, so
# the link order -lmingw32 -lSDL2main -lSDL2 matters and SDL2main must come
# before SDL2. The trailing Windows libraries are what static SDL2 and unicorn
# pull in: without them the link fails on missing WinMM / OLE / socket symbols.
WIN_CXX  = x86_64-w64-mingw32-g++
WIN_OUT  = rcm_emu.exe
WIN_OBJS = $(SRCS:.cpp=.win.o)
WIN_CXXFLAGS = -Wall -g -O2 -std=c++17 -MMD -MP -I. -I$(IMGUI_DIR)                -I$(IMGUI_DIR)/backends -I/usr/x86_64-w64-mingw32/include/SDL2                -DSDL_MAIN_HANDLED
WIN_LIBS = -lmingw32 -lSDL2main -lSDL2 -lunicorn -lpthread            -lwinmm -limm32 -lole32 -loleaut32 -lversion -lsetupapi -lcfgmgr32            -lcomdlg32 -lgdi32 -lrpcrt4 -lws2_32 -luuid -lshell32 -ladvapi32 -luser32
WIN_LDFLAGS = -static -static-libgcc -static-libstdc++

.PHONY: all clean windows test test-display test-storage test-bpmp test-dma test-wifi test-mmufault test-gpu test-writes test-lp0
.PHONY: test-smp test-adsp test-i2c test-tmr test-el0 test-highmem

all: $(OUTPUT)

windows: $(WIN_OUT)

$(WIN_OUT): $(WIN_OBJS)
	$(WIN_CXX) $(WIN_LDFLAGS) -o $@ $^ $(WIN_LIBS)
	@echo "   built $@ ($$(stat -c%s $@) bytes)"

%.win.o: %.cpp
	$(WIN_CXX) $(WIN_CXXFLAGS) -c -o $@ $<

-include $(WIN_OBJS:.o=.d)

$(OUTPUT): $(OBJS)
	$(CXX) $(LDFLAGS) -o $@ $^ $(LIBS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

# Pull in the header-dep .d sidecars produced by -MMD. Silenced on first build
# (or after `make clean`) since the files don't exist yet.
-include $(OBJS:.o=.d)

# ---- Regression tests --------------------------------------------------------
#
# `make test` boots the emulator headless on small self-contained payloads and
# checks what they report. Needs arm-none-eabi-gcc for the BPMP side and
# the AArch64 toolchain for kernelcpu (see tests/kernelcpu/build.sh).
TEST_CC      = arm-none-eabi-gcc
TEST_OBJCOPY = arm-none-eabi-objcopy
TEST_CFLAGS  = -marm -march=armv4t -O2 -ffreestanding -nostdlib -fno-builtin \
               -Wall -Wextra

tests/ccplex/payload.bin: tests/ccplex/payload.c tests/ccplex/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/ccplex/link.ld -o tests/ccplex/payload.elf $<
	$(TEST_OBJCOPY) -O binary tests/ccplex/payload.elf $@

KERNEL_PAYLOADS = tests/kernelcpu/payload.bin tests/kernelcpu/payload_portable.bin
$(KERNEL_PAYLOADS): tests/kernelcpu/build.sh tests/kernelcpu/payload.c tests/kernelcpu/cpu0.S tests/kernelcpu/link.ld
	sh tests/kernelcpu/build.sh $(if $(findstring _portable,$@),portable)

MMU_PAYLOADS = tests/mmufault/payload.bin tests/mmufault/physical.bin
$(MMU_PAYLOADS): tests/mmufault/build.sh tests/mmufault/payload.c tests/mmufault/cpu0.S tests/kernelcpu/link.ld
	sh tests/mmufault/build.sh $(if $(findstring physical,$@),physical)

# Query the headers used by this build, including a custom UNICORN_DIR.
OLD_UNICORN = $(shell printf '%s\n' '#include <unicorn/unicorn.h>' \
	'#if UC_API_MAJOR == 2 && UC_API_MINOR == 0' 'old_unicorn' '#endif' | \
	$(CXX) $(filter -I%,$(CXXFLAGS)) -E -P -x c++ - | grep '^old_unicorn$$')

test-mmufault: $(OUTPUT) $(MMU_PAYLOADS)
	@if test -n "$(OLD_UNICORN)"; then echo "mmufault: skipped (needs Unicorn 2.1 or later)"; \
	else sh tests/mmufault/run.sh ./$(OUTPUT) tests/mmufault; fi

EL0_PAYLOADS = tests/el0/payload.bin tests/el0/mmu.bin
$(EL0_PAYLOADS): tests/el0/build.sh tests/el0/payload.c tests/el0/cpu0.S tests/ccplex/link.ld
	sh tests/el0/build.sh $(if $(findstring mmu,$@),mmu)

test-el0: $(OUTPUT) $(EL0_PAYLOADS)
	@if test -n "$(OLD_UNICORN)"; then echo "el0: skipped (needs Unicorn 2.1 or later)"; \
	else sh tests/el0/run.sh ./$(OUTPUT) tests/el0 && sh tests/el0/run.sh ./$(OUTPUT) tests/el0 mmu; fi

BPMP_PAYLOADS = tests/bpmp/irq.bin tests/bpmp/watchdog.bin tests/bpmp/watchdog_halted.bin
tests/bpmp/events: tests/bpmp/events.cpp t210/bpmp_events.o t210/watchdog.o
	$(CXX) $(CXXFLAGS) -o $@ $^

tests/bpmp/watchdog_halted.bin: BPMP_FLAGS = -DHALTED_EXPIRY
tests/bpmp/watchdog.bin tests/bpmp/watchdog_halted.bin: tests/bpmp/watchdog.c tests/ccplex/link.ld
	$(TEST_CC) $(TEST_CFLAGS) $(BPMP_FLAGS) -T tests/ccplex/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

tests/bpmp/irq.bin: tests/bpmp/irq.c tests/ccplex/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/ccplex/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

tests/joycon/transport: tests/joycon/transport.cpp t210/joycon_rail.o t210/joycon_rail.h
	$(CXX) $(CXXFLAGS) -o $@ $< t210/joycon_rail.o

tests/joycon/payload.bin tests/storage/payload.bin: tests/%/payload.bin: tests/%/payload.c tests/ccplex/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/ccplex/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

tests/storage/block_image: tests/storage/block_image.cpp t210/block_image.o platform.o t210/block_image.h
	$(CXX) $(CXXFLAGS) -o $@ $< t210/block_image.o platform.o

tests/se/payload.bin: tests/se/payload.c tests/se/vectors.h tests/se/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/se/link.ld -o tests/se/payload.elf $<
	$(TEST_OBJCOPY) -O binary tests/se/payload.elf $@

tests/dma/bus: tests/dma/bus.cpp t210/dma_bus.o t210/dma_bus.h t210/memory_map.h
	$(CXX) $(CXXFLAGS) -o $@ $< t210/dma_bus.o

tests/dma/audio: tests/dma/audio.cpp t210/adma.o t210/dma_bus.o t210/memory_map.h
	$(CXX) $(CXXFLAGS) -o $@ $< t210/adma.o t210/dma_bus.o

tests/gpu/memory: tests/gpu/memory.cpp t210/gpu_memory.o t210/dma_bus.o
	$(CXX) $(CXXFLAGS) -o $@ $^

tests/writes/pages: tests/writes/pages.cpp t210/dma_bus.o t210/write_tracker.h
	$(CXX) $(CXXFLAGS) -o $@ $< t210/dma_bus.o

tests/lp0/state: tests/lp0/state.cpp t210/lp0.h t210/memory_map.h
	$(CXX) $(CXXFLAGS) -o $@ $<

tests/gpu/payload.bin tests/writes/payload.bin tests/lp0/payload.bin tests/adsp/payload.bin \
tests/i2c/payload.bin tests/tmr/payload.bin: tests/%/payload.bin: tests/%/payload.c tests/ccplex/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/ccplex/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

WIFI_HOST = tests/wifi/commands tests/wifi/transport
WIFI_OBJECTS = t210/bcm4356.o t210/bcm4356_msgbuf.o t210/bcm4356_wl.o t210/dma_bus.o
tests/wifi/commands: tests/wifi/commands.cpp t210/bcm4356_wl.o
	$(CXX) $(CXXFLAGS) -o $@ $^

tests/wifi/transport: tests/wifi/transport.cpp $(WIFI_OBJECTS)
	$(CXX) $(CXXFLAGS) -o $@ $^

tests/wifi/payload.bin: tests/wifi/build.sh tests/wifi/payload.c tests/wifi/cpu0.c tests/wifi/cpu0.ld tests/ccplex/link.ld
	sh tests/wifi/build.sh

tests/dma/sdmmc.bin: tests/dma/sdmmc.c tests/ccplex/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/ccplex/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

USB_SCENARIOS = 1 2 3 4 5 6 7 8 9 10
USB_PAYLOADS = $(USB_SCENARIOS:%=tests/usb/payload_%.bin)

tests/usb/payload_%.bin: tests/usb/payload.c tests/usb/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -DSCENARIO=$* -T tests/usb/link.ld -o tests/usb/payload_$*.elf $<
	$(TEST_OBJCOPY) -O binary tests/usb/payload_$*.elf $@

DISPLAY_SCENARIOS = 1 2 3 4 5 6
DISPLAY_CASES = $(DISPLAY_SCENARIOS) $(addprefix portable_,$(DISPLAY_SCENARIOS)) cpu_4 cpu_5
DISPLAY_PAYLOADS = $(DISPLAY_CASES:%=tests/display/payload_%.bin)
DISPLAY_P2 = tests/display/p2_1.bin tests/display/p2_2.bin tests/display/p2_3.bin
DISPLAY_HOST = tests/display/timing tests/display/color

tests/display/smmu.bin: tests/display/smmu.c tests/display/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -T tests/display/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

tests/display/p2_%.bin: tests/display/p2.c tests/display/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -DSCENARIO=$* -T tests/display/link.ld -o $(@:.bin=.elf) $<
	$(TEST_OBJCOPY) -O binary $(@:.bin=.elf) $@

$(DISPLAY_HOST): tests/display/%: tests/display/%.cpp t210/dc_%.o t210/dc_%.h
	$(CXX) $(CXXFLAGS) -o $@ $< t210/dc_$*.o

tests/display/payload_portable_%.bin: DISPLAY_FLAGS = -DPORTABLE
tests/display/payload_cpu_%.bin: DISPLAY_FLAGS = -DPORTABLE -DCPU_TILED
tests/display/payload_%.bin: tests/display/payload.c tests/display/link.ld
	$(TEST_CC) $(TEST_CFLAGS) -DSCENARIO=$(lastword $(subst _, ,$*)) $(DISPLAY_FLAGS) \
	    -T tests/display/link.ld -o tests/display/payload_$*.elf $<
	$(TEST_OBJCOPY) -O binary tests/display/payload_$*.elf $@

test-display: $(OUTPUT) $(DISPLAY_PAYLOADS) $(DISPLAY_P2) $(DISPLAY_HOST) tests/display/smmu.bin
	./tests/display/timing
	./tests/display/color
	sh tests/display/p2.sh ./$(OUTPUT) tests/display
	sh tests/display/smmu.sh ./$(OUTPUT) tests/display
	sh tests/display/run.sh ./$(OUTPUT) tests/display

test-storage: $(OUTPUT) tests/storage/block_image tests/storage/payload.bin
	sh tests/storage/run.sh ./$(OUTPUT) tests/storage/payload.bin

test-bpmp: $(OUTPUT) tests/bpmp/events $(BPMP_PAYLOADS)
	./tests/bpmp/events
	sh tests/bpmp/run.sh ./$(OUTPUT) tests/bpmp

test-dma: $(OUTPUT) tests/dma/bus tests/dma/audio tests/dma/sdmmc.bin $(USB_PAYLOADS)
	./tests/dma/bus
	./tests/dma/audio
	sh tests/dma/run.sh ./$(OUTPUT) tests/dma
	sh tests/usb/run.sh ./$(OUTPUT) tests/usb

test-wifi: $(OUTPUT) $(WIFI_HOST) tests/wifi/payload.bin
	./tests/wifi/commands
	./tests/wifi/transport
	sh tests/wifi/run.sh ./$(OUTPUT) tests/wifi/payload.bin

test-gpu: $(OUTPUT) tests/gpu/memory tests/gpu/payload.bin
	./tests/gpu/memory
	sh tests/gpu/run.sh ./$(OUTPUT) tests/gpu/payload.bin

test-writes: $(OUTPUT) tests/writes/pages tests/writes/payload.bin
	./tests/writes/pages
	sh tests/writes/run.sh ./$(OUTPUT) tests/writes/payload.bin

test-lp0: $(OUTPUT) tests/lp0/state tests/lp0/payload.bin
	./tests/lp0/state
	sh tests/lp0/run.sh ./$(OUTPUT) tests/lp0/payload.bin

tests/highmem/payload.bin: tests/highmem/build.sh tests/highmem/payload.c tests/highmem/cpu0.S tests/ccplex/link.ld
	sh tests/highmem/build.sh

test-highmem: $(OUTPUT) tests/highmem/payload.bin
	sh tests/highmem/run.sh ./$(OUTPUT) tests/highmem/payload.bin

tests/smp/gic: tests/smp/gic.cpp t210/gic.o
	$(CXX) $(CXXFLAGS) -o $@ tests/smp/gic.cpp t210/gic.o

tests/smp/payload.bin: tests/smp/build.sh tests/smp/payload.c tests/smp/cpu0.S tests/ccplex/link.ld
	sh tests/smp/build.sh

tests/atomics/payload.bin: tests/atomics/build.sh tests/atomics/cpu0.S tests/atomics/payload.c tests/smp/build.sh tests/smp/payload.c tests/ccplex/link.ld
	sh tests/atomics/build.sh

test-smp: $(OUTPUT) tests/smp/gic tests/smp/payload.bin tests/atomics/payload.bin
	./tests/smp/gic
	sh tests/smp/run.sh ./$(OUTPUT) tests/smp/payload.bin
	sh tests/atomics/run.sh ./$(OUTPUT) tests/atomics/payload.bin

test-adsp: $(OUTPUT) tests/adsp/payload.bin
	sh tests/adsp/run.sh ./$(OUTPUT) tests/adsp/payload.bin

test-i2c: $(OUTPUT) tests/i2c/payload.bin
	sh tests/i2c/run.sh ./$(OUTPUT) tests/i2c/payload.bin

test-tmr: $(OUTPUT) tests/tmr/payload.bin
	sh tests/tmr/run.sh ./$(OUTPUT) tests/tmr/payload.bin

test: test-display test-storage test-bpmp test-dma test-wifi test-mmufault test-gpu test-writes test-lp0 test-smp test-adsp test-i2c test-tmr test-el0 test-highmem tests/ccplex/payload.bin $(KERNEL_PAYLOADS) tests/se/payload.bin tests/joycon/payload.bin tests/joycon/transport
	sh tests/ccplex/run.sh ./$(OUTPUT) tests/ccplex/payload.bin
	sh tests/kernelcpu/run.sh ./$(OUTPUT) tests/kernelcpu/payload.bin
	sh tests/kernelcpu/run.sh ./$(OUTPUT) tests/kernelcpu/payload_portable.bin portable
	sh tests/se/run.sh ./$(OUTPUT) tests/se/payload.bin
	./tests/joycon/transport
	sh tests/joycon/run.sh ./$(OUTPUT) tests/joycon/payload.bin

clean:
	rm -f $(OUTPUT) $(OBJS) $(OBJS:.o=.d) \
	      tests/ccplex/payload.elf tests/ccplex/payload.bin tests/ccplex/out.log tests/ccplex/out_fault_*.log \
	      $(KERNEL_PAYLOADS) tests/kernelcpu/out.log tests/kernelcpu/out_portable.log \
	      $(MMU_PAYLOADS) tests/mmufault/out_*.log \
	      $(EL0_PAYLOADS) tests/el0/out_*.log \
	      tests/highmem/payload.bin tests/highmem/out_*.log \
	      tests/gpu/memory tests/gpu/memory.d tests/gpu/payload.elf tests/gpu/payload.bin tests/gpu/out_*.log \
	      tests/writes/pages tests/writes/pages.d tests/writes/payload.elf tests/writes/payload.bin tests/writes/out_*.log \
	      tests/lp0/state tests/lp0/state.d tests/lp0/payload.elf tests/lp0/payload.bin tests/lp0/out_*.log \
	      tests/smp/gic tests/smp/gic.d tests/smp/payload.bin tests/smp/out_*.log \
	      tests/atomics/payload.bin tests/atomics/out_*.log \
	      tests/adsp/payload.elf tests/adsp/payload.bin tests/adsp/out.log \
	      tests/i2c/payload.elf tests/i2c/payload.bin tests/i2c/out.log \
	      tests/tmr/payload.elf tests/tmr/payload.bin tests/tmr/out.log \
	      tests/joycon/payload.elf tests/joycon/payload.bin tests/joycon/out.log \
	      tests/joycon/transport tests/joycon/transport.d \
	      tests/storage/payload.elf tests/storage/payload.bin tests/storage/out.log \
	      tests/storage/block_image tests/storage/block_image.d \
	      tests/dma/bus tests/dma/bus.d tests/dma/sdmmc.elf tests/dma/sdmmc.bin tests/dma/out.log \
	      tests/dma/audio tests/dma/audio.d \
	      $(WIFI_HOST) $(WIFI_HOST:%=%.d) tests/wifi/payload.bin tests/wifi/out_*.log \
	      $(BPMP_PAYLOADS) $(BPMP_PAYLOADS:.bin=.elf) tests/bpmp/events tests/bpmp/events.d tests/bpmp/out.log \
	      tests/se/payload.elf tests/se/payload.bin tests/se/out.log \
	      tests/usb/payload_*.elf tests/usb/payload_*.bin tests/usb/out_*.log \
	      tests/display/payload_*.elf tests/display/payload_*.bin \
	      tests/display/smmu.elf tests/display/smmu.bin tests/display/out_smmu.log \
	      $(DISPLAY_P2) $(DISPLAY_P2:.bin=.elf) $(DISPLAY_HOST) $(DISPLAY_HOST:%=%.d) tests/display/out_p2.log \
	      $(WIN_OUT) $(WIN_OBJS) $(WIN_OBJS:.o=.d)
