#!/bin/sh
# Usage: sh tests/mmufault/build.sh [physical]
set -eu
here=$(cd "$(dirname "$0")" && pwd)
case ${1:-} in
    '')       target=payload; set -- ;;
    physical) target=physical; set -- -DPHYSICAL ;;
    *) echo "usage: $0 [physical]" >&2; exit 2 ;;
esac
dkp=${DEVKITPRO:-/opt/devkitpro}
if [ -z "${A64:-}" ] && [ -x "$dkp/devkitA64/bin/aarch64-none-elf-gcc" ]; then
    A64=$dkp/devkitA64/bin/aarch64-none-elf-
fi
if [ -z "${ARM:-}" ] && [ -x "$dkp/devkitARM/bin/arm-none-eabi-gcc" ]; then
    ARM=$dkp/devkitARM/bin/arm-none-eabi-
fi
A64=${A64:-aarch64-linux-gnu-}
ARM=${ARM:-arm-none-eabi-}
work=$(mktemp -d "$here/.mmufault.XXXXXX")
trap 'rm -rf "$work"' EXIT
cd "$work"
"${A64}gcc" "$@" -c "$here/cpu0.S" -o cpu0.o
"${A64}ld" -Ttext=0xA0000000 cpu0.o -o cpu0.elf
"${A64}objcopy" -O binary cpu0.elf cpu0.bin
"${ARM}objcopy" -I binary -O elf32-littlearm -B arm \
    --rename-section .data=.rodata,alloc,load,readonly,data,contents cpu0.bin blob.o
"${ARM}gcc" -march=armv4t -marm -Os -ffreestanding -fno-builtin -nostdlib \
    -Wall -Wextra -T "$here/../kernelcpu/link.ld" "$here/payload.c" blob.o -o payload.elf
"${ARM}objcopy" -O binary payload.elf "$here/$target.bin"
