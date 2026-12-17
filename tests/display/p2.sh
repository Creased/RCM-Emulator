#!/bin/sh
# Usage: sh tests/display/p2.sh [rcm_emu] [payload directory]
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/display}
LOG=${LOG:-$PAYLOAD/out_p2.log}
. "$HERE/../isolated.sh"
: >"$LOG"

fail() {
    echo "  FAIL  $* (see $LOG)" >&2
    cat "$LOG" >&2
    exit 1
}

run() {
    name=$1
    number=$2
    shift 2
    mkdir "$name"
    status=0
    (cd "$name" && SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 \
        timeout -k 2 "${LIMIT:-30}" "$EMU" "$PAYLOAD/p2_$number.bin" "$@") \
        >"$name/out.log" 2>&1 || status=$?
    echo "---- $name ----" >>"$LOG"
    cat "$name/out.log" >>"$LOG"
    [ "$status" -eq 0 ] || fail "$name emulator exit $status"
    grep -Fxq '[uartB] p2 done' "$name/out.log" || fail "$name guest did not finish"
    if [ "$number" != 1 ]; then
        grep -Fq '[input-script] WAIT_UART matched' "$name/out.log" || fail "$name marker"
    fi
}

echo "display timing, diagnostics and guest-frame captures"
run timing 1 --display-diagnostics
grep -Fxq '[uartB] p2 PLL registers OK' timing/out.log || fail "display PLL registers"
echo "  ok    PLLD divisor readback and PLLC2/3/A1 lock bits"
grep -Fxq '[uartB] p2 DSI and host1x OK' timing/out.log || fail "DSI and host1x"
echo "  ok    DSI calibration, completion and host1x threshold IRQ"
for head in A B; do
    grep -Fxq "[uartB] p2 timing $head" timing/out.log || fail "missing head $head"
done
echo "  ok    VIC configuration latches and reloads"
echo "  ok    both heads pass stop, continuous, one-shot, syncpoint, W1C and GIC checks"

# Return G only after the pending captures are queued at one script time.
legacy='0 WAIT_UART 1000 p2 ready, +0 SNAP legacy.rgba, +0 UART G'
run default 2 --input-script "$legacy"
run diagnostics 2 --display-diagnostics --input-script "$legacy"
grep -Fxq '[uartB] p2 legacy poll' default/out.log || fail "legacy head A polling"
grep -Fxq '[uartB] p2 timed poll' diagnostics/out.log || fail "diagnostic head A polling"
if grep -Fq '[dcB]' timing/out.log; then
    fail "head B staging caused an unexpected warning"
fi
run colour 3 --display-diagnostics --input-script \
    '0 WAIT_UART 1000 p2 ready, +0 SNAP bypass.rgba, +0 SNAP enabled.rgba,
     +0 SNAP lut.rgba, +0 SNAP disabled.rgba, +0 SNAP background.rgba,
     +0 SNAP blend.rgba, +0 SNAP matrix.rgba, +0 UART G'

for marker in '[dcA] scanout before head enable' '[dcA] zero active dimensions' \
              '[vic] compose before configuration load'; do
    grep -Fq "$marker" diagnostics/out.log || fail "missing $marker"
    if grep -Fq "$marker" default/out.log timing/out.log colour/out.log; then
        fail "unexpected $marker"
    fi
done
python3 -B "$HERE/p2.py" || fail "frame comparison"
echo "display P2: PASS"
