#!/bin/sh
# Usage: sh tests/atomics/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/atomics/payload.bin}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  atomics $soc $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

for soc in erista mariko; do
    log="$(dirname "$PAYLOAD")/out_$soc.log"
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD" --oem "$soc" >"$log" 2>&1 || fail "exit $?"
    grep -Fxq '[uartB] atomics done' "$log" || fail "A57 result"
    grep -Fxq '[uartB] smp done' "$log" || fail "BPMP result"
    echo "  ok    $soc shared counter, ABA, three conflicting stores and four A57 increment loops"
done
