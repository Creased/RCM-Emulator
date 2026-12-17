#!/bin/sh
# Display regression test: run each scenario payload (tests/display/payload.c,
# built with -DSCENARIO=n) and compare the frame the emulator shows with the
# picture the payload drew.
# Usage: tests/display/run.sh [rcm_emu] [payload dir]
set -eu
EMU=$(realpath "${1:-./rcm_emu}")
DIR=$(cd "${2:-tests/display}" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
LIMIT=${LIMIT:-60}
ROOT=$(mktemp -d)

names="pitch window|VIC 270-degree turn into a pitch surface|VIC turn into a block-linear surface|DC column scan with an address offset|VIC block-linear source|V mirror with window D blended over"

run() {
    id=$1
    n=${id##*_}
    work="$ROOT/$id"
    mkdir "$work"
    # Each emulator sees an empty working directory, including on parallel runs.
    (cd "$work" && exec env SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 \
        timeout -k 2 "$((LIMIT + 5))" "$EMU" "$DIR/payload_$id.bin" > out.log 2>&1) &
    pid=$!
    t=0
    until grep -q 'display test: ready' "$work/out.log" 2>/dev/null; do
        kill -0 "$pid" 2>/dev/null || break
        [ "$t" -lt "$LIMIT" ] || break
        sleep 1
        t=$((t + 1))
    done
    # The renderer writes a snapshot about a second after the frame changes.
    if grep -q 'display test: ready' "$work/out.log"; then
        sleep 3
    fi
    kill "$pid" 2>/dev/null || :
    wait "$pid" 2>/dev/null || :
    name=$(echo "$names" | cut -d'|' -f"$n")
    if ! grep -q 'display test: ready' "$work/out.log"; then
        echo "  FAIL  $id: guest did not signal readiness"
        return 1
    fi
    case "$id" in
        portable_3|portable_4|portable_5)
            if ! grep -q 'display test: tiled output OK' "$work/out.log"; then
                echo "  FAIL  $id: CPU readback of tiled VIC output"
                return 1
            fi ;;
    esac
    if ! python3 "$HERE/check.py" "$n" "$work/last_fb.rgba" "$work/last_fb.meta"; then
        echo "  FAIL  $id: $name"
        return 1
    fi
    hash=$(sha256sum "$work/last_fb.rgba")
    echo "  ok    $id: $name (${hash%% *})"
}

# Keep at most six emulator processes running at a time.
batch() {
    pids=""
    for id in "$@"; do
        run "$id" > "$ROOT/$id.txt" 2>&1 &
        pids="$pids $!"
    done
    for p in $pids; do
        wait "$p" || fail=1
        cat "$ROOT/$1.txt"
        shift
    done
}

echo "display test:"
fail=0
batch 1 2 3 4 5 6
batch portable_1 portable_2 portable_3 portable_4 portable_5 portable_6
batch cpu_4 cpu_5
if [ "$fail" -ne 0 ]; then
    echo "display test: FAIL (logs and frames in $ROOT)"
    exit 1
fi
rm -rf "$ROOT"
echo "display test: PASS"
