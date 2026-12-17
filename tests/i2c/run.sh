#!/bin/sh
# Usage: sh tests/i2c/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/i2c/payload.bin}
LOG=${LOG:-tests/i2c/out.log}
. "$(dirname "$0")/../isolated.sh"
: >"$LOG"

fail() {
    echo "  FAIL  I2C $soc $* (see $LOG)" >&2
    cat "$soc.log" >&2
    exit 1
}

for soc in erista mariko; do
    status=0
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD" --oem "$soc" >"$soc.log" 2>&1 || status=$?
    cat "$soc.log" >>"$LOG"
    [ "$status" = 0 ] || fail "emulator exit $status"
    for marker in 'normal and FIFO' 'independent packet NACKs' 'masking and W1C' \
                  'STMFTS normal and packet' 'TMP451 and MAX77620'; do
        grep -Fxq "[uartB] i2c $marker OK" "$soc.log" || fail "missing $marker"
    done
    echo "  ok    $soc I2C4/6 NACKs, I2C1/5 reads, I2C3 touch and interrupt isolation"
done
