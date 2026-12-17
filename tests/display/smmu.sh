#!/bin/sh
# Usage: sh tests/display/smmu.sh [rcm_emu] [payload directory]
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/display}
LOG=${LOG:-$PAYLOAD/out_smmu.log}
. "$HERE/../isolated.sh"

fail() {
    echo "  FAIL  display DMA $* (see $LOG)" >&2
    cat "$LOG" >&2
    exit 1
}

# One capture per NC_HOST_TRIG. The guest waits for 'G' before starting DC-A.
script='0 WAIT_UART 10000 display dma ready, +0 SNAP missing.rgba,
    +0 SNAP translated.rgba, +0 SNAP denied.rgba, +0 SNAP bypass.rgba, +0 UART G'
SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-60}" \
    "$EMU" "$PAYLOAD/smmu.bin" --display-diagnostics --input-script "$script" >"$LOG" 2>&1 ||
    fail "emulator exit $?"
grep -Fq '[input-script] WAIT_UART matched' "$LOG" || fail "guest synchronization"
grep -Fxq '[uartB] display dma done' "$LOG" || fail "guest validation"

python3 -B "$HERE/check.py" 1 translated.rgba translated.meta || fail "translated pixels"
python3 -B - "$HERE" <<'PY' || fail "masked or identity pixels"
import sys
from array import array

sys.path.insert(0, sys.argv[1])
from check import read_frame

for name, argb in (("missing", 0xFF000000), ("denied", 0xFF000000), ("bypass", 0xFF2468AC)):
    w, h, frame = read_frame(name + ".rgba", name + ".meta")
    if (w, h) != (720, 1280) or frame != array("I", [argb]) * (w * h):
        raise SystemExit(f"{name} expected a solid {argb:08X} panel")
PY
echo "  ok    VIC and DC-A scattered pages, fault isolation, repair and translation bypass"
