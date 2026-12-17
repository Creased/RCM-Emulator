#!/bin/sh
# Usage: sh tests/dma/run.sh [rcm_emu] [payload directory]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/dma}
LOG=${LOG:-$PAYLOAD/out.log}
. "$(dirname "$0")/../isolated.sh"

# Two synthetic sectors per medium, each a different repeated byte.
sectors() {
    for marker in "$@"; do
        printf '%512s' '' | tr ' ' "$marker"
    done
}
sectors A B >card.img
sectors C D >gpp.raw
sectors E F >card.expected
sectors G H >gpp.expected

fail() {
    echo "  FAIL  SDMMC DMA $* (see $LOG)" >&2
    cat "$LOG" >&2
    exit 1
}

SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
    "$EMU" "$PAYLOAD/sdmmc.bin" --sd card.img --rawnand gpp.raw >"$LOG" 2>&1 ||
    fail "emulator exit $?"
for marker in 'SDMMC1 OK' 'SDMMC4 OK' 'sdmmc done'; do
    grep -Fxq "[uartB] dma $marker" "$LOG" || fail "missing $marker"
done
cmp card.expected card.img || fail "SD card contents"
cmp gpp.expected gpp.raw || fail "eMMC contents"
echo "  ok    SDMMC1 and SDMMC4 translated SDMA and ADMA2, atomic fault handling"
