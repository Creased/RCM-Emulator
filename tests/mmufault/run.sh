#!/bin/sh
# Requires the CPU MMU in Unicorn 2.1 or later.
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/mmufault}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  mmufault $name $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

run() {
    name=$1
    log="$PAYLOAD/out_$name.log"
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD/$name.bin" --oem erista >"$log" 2>&1 ||
        fail "emulator exit $?"
    grep -Fxq "[uartB] mmufault $2" "$log" || fail "unexpected CPU0 mailbox"
}

run payload 'result=00000001 mmu=00000001 repairs=00000002 read=96000007 write=9600004F fixup=96000005'
echo "  ok    EL1h translation and write permission aborts repaired and retried once"
echo "  ok    NULL LDXR fault uses an ELR fixup without a mapping"

run physical 'result=00000000 mmu=00000001 repairs=00000000 read=00000000 write=00000000 fixup=00000000'
grep -Fq '[ccplex] CPU0 read of unmapped 0x30000078 at PC=' "$log" ||
    fail "missing physical bus diagnostic"
grep -Fxq '[uartB] last ESR=00000000 FAR=0000000000000000 ELR=0000000000000000' "$log" ||
    fail "missing physical backing reached an EL1 handler"
echo "  ok    valid translation to unbacked physical memory stops CPU0"
