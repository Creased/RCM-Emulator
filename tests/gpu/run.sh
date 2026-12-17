#!/bin/sh
# Usage: sh tests/gpu/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/gpu/payload.bin}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  GPU $board $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

for board in erista mariko; do
    log="$(dirname "$PAYLOAD")/out_$board.log"
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD" --oem "$board" >"$log" 2>&1 ||
        fail "emulator exit $?"
    for marker in "$board" 'isolated channels and input retry OK' \
        'output retry OK' 'ring wrap and unbind OK'; do
        grep -Fxq "[uartB] gpu $marker" "$log" || fail "missing $marker"
    done
    echo "  ok    $board GM20B linear and pitched copy, channel isolation, faults and ring wrap"
done
