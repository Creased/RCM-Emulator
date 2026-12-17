#!/bin/sh
# Usage: sh tests/writes/run.sh [rcm_emu] [payload.bin]
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/writes/payload.bin}
. "$HERE/../isolated.sh"

# One synthetic SD sector. All 128 little-endian ARGB words are 0xFF4698B1.
python3 -c 'from pathlib import Path; Path("card.img").write_bytes(bytes.fromhex("b19846ff") * 128)'
script='0 WAIT_UART 10000 writes ready, +0 SNAP initial.rgba, +0 SNAP idle.rgba,
    +0 SNAP bpmp.rgba, +0 SNAP byte.rgba, +0 SNAP vic.rgba, +0 SNAP sd.rgba,
    +0 SNAP unrelated.rgba, +0 SNAP cpu0.rgba, +0 SNAP final.rgba, +0 UART G'

fail() {
    echo "  FAIL  writes $mode $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

for mode in default tracked; do
    mkdir "$mode"
    log="$(dirname "$PAYLOAD")/out_$mode.log"
    (
        cd "$mode"
        unset RCM_EMU_TRACK_WRITES
        if [ "$mode" = tracked ]; then export RCM_EMU_TRACK_WRITES=1; fi
        SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-60}" \
            "$EMU" "$PAYLOAD" --oem erista --display-diagnostics --input-script "$script" \
            --sd "$test_work/card.img" --overlay
    ) >"$log" 2>&1 || fail "emulator exit $?"
    grep -Fq '[input-script] WAIT_UART matched' "$log" || fail "guest synchronization"
    grep -Fxq '[uartB] writes done' "$log" || fail "guest completion"
    if [ "$mode" = default ] && grep -Fq '[writes] clean frames=' "$log"; then
        fail "tracking enabled without opt-in"
    fi
done

python3 -B - "$HERE/../display" <<'PY'
from array import array
import sys

sys.path.insert(0, sys.argv[1])
from check import read_frame

expected = array("I", [0xFF112233]) * (720 * 1280)
for name in ("initial", "idle", "bpmp", "byte", "vic", "sd", "unrelated", "cpu0", "final"):
    if name == "bpmp":
        expected[-1] = 0xFF771122
    elif name == "byte":
        expected[-1] = 0xFF771166
    elif name == "vic":
        start = 0xE00 // 4
        expected[start:start + 256] = array("I", [0xFFCA713B]) * 256
    elif name == "sd":
        start = 0x2E00 // 4
        expected[start:start + 128] = array("I", [0xFF4698B1]) * 128
    elif name == "cpu0":
        expected[0] = 0xFFABCDEF

    for mode in ("default", "tracked"):
        path = f"{mode}/{name}"
        w, h, frame = read_frame(path + ".rgba", path + ".meta")
        if (w, h) != (720, 1280):
            raise SystemExit(f"{path} wrong frame size {w}x{h}")
        if frame != expected:
            i = next(i for i, pixel in enumerate(frame) if pixel != expected[i])
            raise SystemExit(f"{path} ({i % w},{i // w}) got {frame[i]:08X}, expected {expected[i]:08X}")
print("  ok    all nine panel frames match for BPMP, VIC, SDMMC and CPU0 writes")
PY

clean=$(sed -n 's/^\[writes\] clean frames=\([0-9][0-9]*\).*/\1/p' "$log")
[ "${clean:-0}" -ge 2 ] || fail "expected at least two static frames skipped"
echo "  ok    tracker skipped $clean clean frames"
