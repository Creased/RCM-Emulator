#!/bin/sh
# Link a freestanding AArch64 driver into the BPMP payload as binary data.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
dkp=${DEVKITPRO:-/opt/devkitpro}
if [ -z "${A64:-}" ]; then
    A64=aarch64-linux-gnu-
    if [ -x "$dkp/devkitA64/bin/aarch64-none-elf-gcc" ]; then
        A64=$dkp/devkitA64/bin/aarch64-none-elf-
    fi
fi
if [ -z "${ARM:-}" ]; then
    ARM=arm-none-eabi-
    if [ -x "$dkp/devkitARM/bin/arm-none-eabi-gcc" ]; then
        ARM=$dkp/devkitARM/bin/arm-none-eabi-
    fi
fi
work=$(mktemp -d "$here/.wifi.XXXXXX")
trap 'rm -rf "$work"' EXIT
cd "$work"
"${A64}gcc" -Os -ffreestanding -fno-builtin -fno-stack-protector -fno-pie \
    -mgeneral-regs-only -Wall -Wextra -c "$here/cpu0.c" -o cpu0.o
"${A64}ld" -T "$here/cpu0.ld" cpu0.o -o cpu0.elf
"${A64}objcopy" -O binary cpu0.elf cpu0.bin
"${ARM}objcopy" -I binary -O elf32-littlearm -B arm \
    --rename-section .data=.rodata,alloc,load,readonly,data,contents cpu0.bin blob.o
"${ARM}gcc" -marm -march=armv4t -Os -ffreestanding -fno-builtin -nostdlib \
    -Wall -Wextra -T "$here/../ccplex/link.ld" "$here/payload.c" blob.o -o payload.elf
"${ARM}objcopy" -O binary payload.elf "$here/payload.bin"
