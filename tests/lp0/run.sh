#!/bin/sh
# Usage: sh tests/lp0/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/lp0/payload.bin}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  lp0 $name $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

once() {
    [ "$(grep -Fc "$1" "$log")" -eq 1 ] || fail "expected exactly one $1"
}

run() {
    name=$1
    log="$(dirname "$PAYLOAD")/out_$name.log"
    status=0
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "$3" \
        "$EMU" "$PAYLOAD" --oem erista --input-script "0 UART $2, 50 POWER 10, 100 UART G" \
        >"$log" 2>&1 || status=$?
    once '[uartB] lp0 cold'
    once '[lp0] enter'
    once '[input-script] POWER down'
    if grep -Fq '[uartB] FAIL' "$log"; then fail "guest assertion"; fi
    if [ "$name" != resume ] && grep -Eq '\[lp0\] resume|\[uartB\] lp0 done' "$log"; then
        fail "unexpected resume"
    fi
}

run resume A "${LIMIT:-30}"
[ "$status" = 0 ] || fail "exit $status"
once '[lp0] resume'
once '[uartB] lp0 done'
echo "  ok    LP0 retained RAM, PMC scratch, wake reason, time and script position"

run masked M "${MASK_LIMIT:-3}"
[ "$status" = 124 ] || fail "expected to stay asleep until timeout, got $status"
once '[lp0] POWER masked'
once '[input-script] sequence complete'
echo "  ok    masked POWER left the guest asleep"

run invalid I "${LIMIT:-30}"
[ "$status" = 0 ] || fail "exit $status"
once '[lp0] invalid warmboot'
echo "  ok    rejected SCRATCH1 outside retained RAM"
