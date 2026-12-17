#!/bin/sh
# Usage: sh tests/joycon/run.sh [rcm_emu] [payload]
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/joycon/payload.bin}
LOG=${LOG:-tests/joycon/out.log}
. "$(dirname "$0")/../isolated.sh"

# Start without a --joycon option to exercise the detached default. A 1 s
# marker timeout exceeds the guest's 500 ms wait for the first attachment.
cat >rails.txt <<'EOF'
0 WAIT_UART 1000 rail ready
+0 WAIT_UART 20 absent marker
+50 JC L ATTACH
+100 JC R ATTACH
+0 UART ignored
+100 JC L DOWN ON
+0 JC L STICK 1291 3345
+0 JC L BATTERY 1
+0 JC R A ON
+0 JC R STICK 2000 2300
+0 JC R BATTERY 3
+100 JC L DOWN OFF
+0 JC L STICK 2048 2048
+0 JC L BATTERY 4
+0 JC R A OFF
+0 JC R STICK 2048 2048
+0 JC R BATTERY 4
+100 JC L DETACH
+100 JC L ATTACH
+100 JC R DETACH
+100 JC R ATTACH
+100 JC L DETACH
+0 JC R DETACH
+0 UART Z
EOF

fail=0
expect() {
    if ! grep -Fxq -- "$1" run.log; then
        echo "  FAIL  missing $1"
        fail=1
    fi
}

run_case() {
    initial=$1
    shift
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout 60 "$EMU" "$PAYLOAD" \
        --oem erista "$@" >run.log 2>&1
    status=$?
    cat run.log >>"$LOG" || exit 1
    echo "joycon test, initial $initial (emulator exit $status)"
    if [ "$status" -ne 0 ]; then
        echo "  FAIL  exit $status (124 = timed out)"
        fail=1
    fi
    expect "[uartA] initial $initial"
    expect '[uartA] joycon test done'
    if [ "$initial" = none ]; then
        expect '[uartB] rail ready'
        expect '[input-script] UART skipped: right Joy-Con owns UART-B'
        for result in matched timeout; do
            if ! grep -Fq "[input-script] WAIT_UART $result @" run.log; then
                echo "  FAIL  WAIT_UART $result"
                fail=1
            fi
        done
        expect '[uartA] both pressed, sticks and batteries changed'
        expect '[uartA] both released and neutral'
        expect '[uartB] rail console restored'
        for side in left right; do
            if [ "$(grep -Fxc "[uartA] $side calibrated and neutral" run.log)" -ne 2 ]; then
                echo "  FAIL  expected $side calibration at attach and reconnect"
                fail=1
            fi
        done
    fi
    if grep -F '[uartA] FAIL' run.log; then
        fail=1
    fi
}

: >"$LOG" || exit 1
run_case none --input-script rails.txt
for side in left right both; do
    run_case "$side" --joycon "$side"
done

# Fail fast on a wrong side, an invalid value or an unknown attachment.
reject() {
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout 5 "$EMU" "$PAYLOAD" "$@" >run.log 2>&1
    status=$?
    cat run.log >>"$LOG" || exit 1
    if [ "$status" -ne 1 ] || ! grep -Eq 'invalid Joy-Con event|--joycon expects' run.log; then
        echo "  FAIL  expected argument rejection for $*"
        fail=1
    fi
}
reject --joycon docked
reject --input-script '0 JC L A ON'
reject --input-script '0 JC R BATTERY 5'
reject --input-script '0 JC L STICK 4096 2048'
[ "$fail" -eq 0 ] && echo "joycon test: PASS" || echo "joycon test: FAIL ($LOG)"
exit "$fail"
