#!/bin/sh
# Usage: sh tests/highmem/run.sh [rcm_emu] [payload.bin]
set -eu
EMU=${1:-./rcm_emu}
PAYLOAD=${2:-tests/highmem/payload.bin}
. "$(dirname "$0")/../isolated.sh"
printf DATA >marker.bin
printf 'LOW!HIGH' >split.bin

fail() {
    echo "  FAIL  highmem $name $* (see $log)" >&2
    cat "$log" >&2
    exit 1
}

run() {
    name=$1
    shift
    log="$(dirname "$PAYLOAD")/out_$name.log"
    status=0
    SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 2 "${LIMIT:-30}" \
        "$EMU" "$PAYLOAD" --oem erista "$@" >"$log" 2>&1 || status=$?
}

check() {
    [ "$status" = 0 ] || fail "exit $status"
    grep -Fxq "[uartB] highmem start=00000001 result=$1" "$log" || fail "CPU0 mailbox"
    grep -Fxq '[uartB] highmem low guards OK' "$log" || fail "alias guard"
}

run default
check '00000000 loaded=00000000 first=00000000 middle=00000000 last=00000000'
grep -Fq '[ccplex] CPU0 read of unmapped 0x100000000 at PC=' "$log" ||
    fail "missing bus diagnostic"
echo "  ok    default 2G leaves the first high word unmapped"

run 4g --dram 4G --load marker.bin@0x14000C000 --load split.bin@0xFFFFFFFC
check '00000001 loaded=41544144 first=CAFE0001 middle=CAFE0002 last=CAFE0003'
grep -Fxq '[uartB] highmem split LOW!' "$log" || fail "split load below 4 GiB"
echo "  ok    4G split load and high DRAM readback, low memory intact"

run overflow --dram 4G --load marker.bin@0x17FFFFFFE
if [ "$status" -eq 0 ] || [ "$status" -ge 124 ] || grep -Fq '[uartB] highmem ' "$log"; then
    fail "expected --load rejection before boot, got exit $status"
fi
echo "  ok    rejected a four-byte load straddling the end of DRAM"
