#!/bin/sh
# Usage: sh tests/tmr/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/tmr/payload.bin}
LOG=${LOG:-tests/tmr/out.log}
. "$(dirname "$0")/../isolated.sh"

fail() {
    echo "  FAIL  TMR10..13 and UART-B $* (see $LOG)" >&2
    cat "$LOG" >&2
    exit 1
}

printf '0 WAIT_UART 1000 UART-B ready\n+15 UART k\n' >uart.txt
SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-15}" \
    "$EMU" "$PAYLOAD" --input-script uart.txt >"$LOG" 2>&1 || fail "emulator exit $?"
grep -Fxq '[uartB] tmr one-shot OK' "$LOG" || fail "one-shot timing or SPI"
grep -Fxq '[uartB] tmr periodic OK' "$LOG" || fail "periodic phase or acknowledge"
echo "  ok    TMR10..13 at 19.2 MHz, SPI 176..179, periodic phase and TMR8 at 1 MHz"
grep -Fq '[input-script] WAIT_UART matched' "$LOG" || fail "UART-B input marker"
grep -Fxq '[uartB] uart IRQ OK' "$LOG" || fail "UART-B interrupt handling"
echo "  ok    UART-B SPI 37, RX priority, THRE acknowledgement, DLAB and scripted RX"
