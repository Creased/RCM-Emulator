#!/bin/sh
# linux/mkdtb.sh IN.dtb OUT.dtb [INITRAMFS.cpio] [2g|4g|smp]
# Hand off from earlycon to the 8250 driver before
# Linux frees its early console code. UART-B normally hosts the right rail.
set -eu
if [ "$#" -lt 2 ] || [ "$#" -gt 4 ]; then
    echo "usage: sh $0 IN.dtb OUT.dtb [INITRAMFS.cpio] [2g|4g|smp]" >&2
    exit 2
fi
case ${4:-} in
    ""|2g|4g|smp) ;;
    *) echo "Expected 2g, 4g or smp" >&2; exit 2 ;;
esac
if [ -z "${DTC:-}" ]; then
    DTC=$HOME/l4t/kernel/kernel-4.9/scripts/dtc/dtc
    if [ ! -x "$DTC" ]; then DTC=dtc; fi
fi
IN=$1; OUT=$2
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
"$DTC" -I dtb -O dts -q -o "$T/in.dts" "$IN"
cpus="maxcpus=1 nosmp"
if [ "${4:-}" = smp ]; then cpus=""; fi
ARGS=${BOOTARGS:-"earlycon=uart8250,mmio32,0x70006040 console=ttyS1,115200n8 $cpus loglevel=8 ignore_loglevel clk_ignore_unused printk.time=1"}
if [ -n "${3:-}" ]; then
    bytes=$(wc -c <"$3")
    end=$(printf '%x' "$((0x88000000 + bytes))")
    ARGS="$ARGS rdinit=/init"
fi
python3 - "$T/in.dts" "$T/out.dts" "$ARGS" <<'PY'
import re, sys
s = open(sys.argv[1]).read()
args = sys.argv[3]
s, n = re.subn(r'(\n\tchosen \{[^}]*?bootargs = )"[^"]*";', lambda m: m.group(1) + '"' + args + '";', s, count=1)
if n != 1:
    raise SystemExit("no /chosen bootargs found")
if any(opt.split(",")[0] == "console=ttyS1" for opt in args.split()):
    s += """
&{/chosen} {
    stdout-path = "serial1:115200n8";
};
&{/serial@70006040} {
    compatible = "ns16550a";
    reg-io-width = <4>;
    reg-shift = <2>;
    status = "okay";
    /delete-property/ nvidia,invert-txd;
    /delete-property/ nvidia,invert-rts;
    /delete-node/ joyconr;
};
"""
open(sys.argv[2], "w").write(s)
PY
"$DTC" -I dts -O dtb -q -o "$T/board.dtb" "$T/out.dts"
if [ -n "${3:-}" ]; then
    fdtput -t x "$T/board.dtb" /chosen linux,initrd-start 0 88000000
    fdtput -t x "$T/board.dtb" /chosen linux,initrd-end 0 "$end"
fi
case ${4:-} in
    2g) fdtput -t x "$T/board.dtb" /memory@80000000 reg 0 80000000 0 80000000 ;;
    4g|smp) fdtput -t x "$T/board.dtb" /memory@80000000 reg 0 80000000 1 0 ;;
esac
cp "$T/board.dtb" "$OUT"
echo "built $OUT"
