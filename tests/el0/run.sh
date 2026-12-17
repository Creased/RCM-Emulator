#!/bin/sh
# sh tests/el0/run.sh [rcm_emu] [directory] [mmu]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/el0}
case ${3:-} in
    '')  name=payload; faults='read=00000000 write=00000000 fetch=00000000' ;;
    mmu) name=mmu; faults='read=92000006 write=92000046 fetch=82000006' ;;
    *) echo "usage: $0 [rcm_emu] [directory] [mmu]" >&2; exit 2 ;;
esac
LOG=${LOG:-$PAYLOAD/out_$name.log}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  EL0 $name $* (see $LOG)" >&2
    cat "$LOG" >&2
    exit 1
}

SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
    "$EMU" "$PAYLOAD/$name.bin" --oem erista >"$LOG" 2>&1 || fail "exit $?"
grep -Fxq "[uartB] el0 result=00000001 svc=5600A51C irq=0000001B $faults" "$LOG" ||
    fail "mailbox result (failure line in hex)"
echo "  ok    EL0 $name SVC, timer IRQ, banked stacks and ERET"
if [ "$name" = mmu ]; then
    echo "  ok    EL0 L2 translation faults on load, store, register pairs and fetch"
fi
