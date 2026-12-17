#!/bin/sh
# Usage: sh tests/storage/run.sh [rcm_emu] [payload]
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/storage/payload.bin}
LOG=${LOG:-tests/storage/out.log}
. "$HERE/../isolated.sh"
: >"$LOG"
mkdir unit
(cd unit && "$HERE/block_image")

# A malformed layout must fail at mount time, before the guest starts.
reject() {
    status=0
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 10 \
        "$EMU" "$PAYLOAD" "$@" >invalid.log 2>&1 || status=$?
    cat invalid.log >>"$LOG"
    if [ "$status" -ne 1 ] || ! grep -q '^\[storage\]' invalid.log ||
       grep -q '^\[uartB\]' invalid.log; then
        echo "  FAIL  expected storage error for $* (see $LOG)" >&2
        exit 1
    fi
}

truncate -s 512 raw raw.00 gap.00 gap.02
truncate -s 513 unaligned
truncate -s 8M short
truncate -s 8389120 combined.img
for flag in --boot0 --boot1 --rawnand; do
    reject --emmc combined.img "$flag" raw.00
done
reject --boot1 raw --boot1 raw.00
reject --boot0 raw --boot1 ./raw
ln -s combined.img same.img
reject --sd same.img --emmc combined.img
reject --boot0 --overlay
reject --rawnand
reject --rawnand raw
reject --rawnand gap
reject --rawnand missing
reject --sd missing
reject --boot1 unaligned
reject --boot0 short
reject --emmc short
chmod a-w combined.img
if [ ! -w combined.img ]; then
    reject --emmc combined.img
fi
echo "  ok    rejected ambiguous, missing and malformed inputs"

fail() {
    echo "  FAIL  $layout $mode $* (see $LOG)" >&2
    cat "$mode.log" >&2
    exit 1
}

run() {
    mode=$1
    shift
    status=0
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD" "$@" >"$mode.log" 2>&1 || status=$?
    echo "---- $layout $mode ----" >>"$LOG"
    cat "$mode.log" >>"$LOG"
    [ "$status" -eq 0 ] || fail "emulator exit $status"
    for phase in original reread 'warm reset'; do
        marker="[uartB] storage $phase OK"
        [ "$(grep -Fxc "$marker" "$mode.log")" -eq 1 ] || fail "expected one $marker"
    done
    sha256sum --check "$mode.sha256" >>"$LOG" || fail "image contents"
    echo "  ok    $layout $mode, guest readback, warm reset and disk hashes"
}

echo "SDMMC storage test"
for layout in combined single split; do
    mkdir "$layout"
    (
        cd "$layout"
        python3 -B "$HERE/fixtures.py" "$layout"
        case "$layout" in
            combined) set -- --sd card.img --emmc emmc.img ;;
            single)   set -- --sd card.img --boot0 boot0 --boot1 boot1 --rawnand gpp.raw ;;
            split)    ln -s card.img sd.img  # Exercise automatic SD discovery.
                      set -- --boot0 boot0 --boot1 boot1 --rawnand gpp ;;
        esac
        chmod a-w ./*
        run overlay --overlay "$@"
        chmod u+w ./*
        # A fresh process must see every original byte before it can write.
        # Only the disposable fixtures in this directory are mounted.
        run direct "$@"
    )
done
echo "storage test PASS"
