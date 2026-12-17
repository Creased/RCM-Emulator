#!/bin/sh
# Usage: sh tests/wifi/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/wifi/payload.bin}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  Wi-Fi $board $mode $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

marker() {
    grep -Fxq "[uartB] wifi $1" "$log" || fail "missing $1"
}

run() {
    board=$1
    mode=$2
    prefix=
    if [ "$board" = mariko ]; then prefix=mariko_; fi
    log="$(dirname "$PAYLOAD")/out_$prefix$mode.log"
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD" --oem "$board" --wifi-radio "$mode" >"$log" 2>&1 ||
        fail "emulator exit $?"
    marker "$board"
    marker "$mode"
    marker "guest done"
    if [ "$mode" = healthy ]; then
        marker "link, BAR relocation and EROM OK"
        marker "INTx scan join echo disconnect OK"
        marker "AFI fault repaired"
        marker "MSI scan join echo disconnect OK"
    fi
    echo "  ok    CPU0 PCIe Wi-Fi $board $mode"
}

run erista healthy
run erista faulty
run erista absent
run mariko healthy
run mariko faulty
run mariko absent
