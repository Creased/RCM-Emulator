#!/bin/sh
# Usage: sh tests/adsp/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/adsp/payload.bin}
LOG=${LOG:-tests/adsp/out.log}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  ADSP $* (see $LOG)" >&2
    cat "$LOG" >&2
    exit 1
}

SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
    "$EMU" "$PAYLOAD" >"$LOG" 2>&1 || fail "emulator exit $?"
for marker in 'physical mailbox and AGIC' 'ADMA interrupt banks' 'clock stop and private ARAM' \
    'IRQ entry and return' 'write denial' 'reset and APE SMMU'; do
    grep -Fxq "[uartB] adsp $marker OK" "$LOG" || fail "missing $marker"
    echo "  ok    ADSP $marker"
done
