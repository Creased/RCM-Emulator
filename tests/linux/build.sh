#!/bin/sh
# Build a static AArch64 /init and an uncompressed newc initramfs.
# Usage: A64=aarch64-linux-gnu- sh tests/linux/build.sh [output.cpio]
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-$here/initramfs.cpio}
dkp=${DEVKITPRO:-/opt/devkitpro}
if [ -z "${A64:-}" ] && [ -x "$dkp/devkitA64/bin/aarch64-none-elf-gcc" ]; then
    A64=$dkp/devkitA64/bin/aarch64-none-elf-
fi
A64=${A64:-aarch64-linux-gnu-}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

"${A64}gcc" -Os -ffreestanding -fno-builtin -fno-stack-protector -mgeneral-regs-only \
    -fno-pie -no-pie -static -nostdlib -Wall -Wextra -Wl,-e,_start,-s,-z,max-page-size=4096 \
    "$here/init.c" "$here/fb.c" "$here/pcm.c" -o "$work/init"
python3 -B "$here/pack.py" "$work/init" "$out"
echo "Built $out ($(wc -c <"$out") bytes)"
