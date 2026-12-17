#!/bin/sh
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/bpmp}
LOG=${LOG:-tests/bpmp/out.log}
. "$HERE/../isolated.sh"
: >"$LOG"

fail() {
    echo "  FAIL  $guest $* (see $LOG)" >&2
    cat guest.log >&2
    exit 1
}

run() {
    guest=$1
    shift
    status=0
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-20}" \
        "$EMU" "$PAYLOAD/$guest.bin" "$@" >guest.log 2>&1 || status=$?
    echo "---- $guest ----" >>"$LOG"
    cat guest.log >>"$LOG"
    [ "$status" -eq 0 ] || fail "exit $status"
    if grep -Eq 'FAIL|FATAL|NOP-slide' guest.log; then fail "guest error"; fi
}

once() {
    [ "$(grep -Fc "$1" guest.log)" -eq 1 ] || fail "expected exactly one $1"
}

run irq --input-script '30 VOL_UP 50, 90 VOL_UP 1, 100 VOL_UP 1'
for phase in 'edge wake' 'timer wake' 'level retrigger' 'Thumb return' 'sleeping pulse' 'irq done'; do
    once "[uartB] bpmp $phase"
done
echo "  ok    BPMP wake selection, GPIO edge and level, ARM and Thumb IRQ return"

for name in watchdog watchdog_halted; do
    run "$name"
    for phase in serviced 'disable ok' 'awaiting reset' 'PASS reason=1'; do
        once "[uartB] watchdog: $phase"
    done
    once "[watchdog] WDT4 expired"
    once "Soft reboot complete (SoC reset, DRAM wiped)"
    echo "  ok    $name service, disable and one watchdog reset"
done
echo "bpmp test: PASS"
