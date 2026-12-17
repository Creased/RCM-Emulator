#!/bin/sh
# Optional L4T smoke test. Needs an MMU-capable emulator, dtc and fdtput.
set -eu
usage() {
    echo "usage: [PCM=1] sh $0 ./rcm_emu IMAGE tegra210-odin.dtb [2g|4g|smp|panel]" >&2
    exit 2
}
[ "$#" -ge 3 ] && [ "$#" -le 4 ] || usage
mode=${4:-2g}
case $mode in 2g|4g|smp|panel) ;; *) usage ;; esac
pcm=${PCM:-0}
suffix=
case $pcm in
    0) ;;
    1) suffix=_pcm ;;
    *) usage ;;
esac
here=$(cd "$(dirname "$0")" && pwd)
boot="$here/../../linux"
EMU=$1
PAYLOAD=$2
dtb=$(realpath "$3")
LOG=${LOG:-$here/out_$mode$suffix.log}
. "$here/../isolated.sh"

# Build in the isolated directory so concurrent profiles cannot share a
# generated shim, edited DTB, initramfs, settings or SD image.
cp "$boot/boot.c" "$boot/shim.S" "$boot/link.ld" "$boot/build.sh" .
sh ./build.sh
sh "$here/build.sh" initramfs.cpio
profile=$mode
if [ "$mode" = panel ]; then profile=2g; fi
BOOTARGS= sh "$boot/mkdtb.sh" "$dtb" board.dtb initramfs.cpio "$profile"
set --
if [ "$profile" != 2g ]; then
    set -- --dram 4G
fi

# Send a command through the 8250 driver after the file-backed script.
# The help text can only be produced by a command read from /dev/console.
printf '%s\n' '0 WAIT_UART 65000 RCM_INIT rc complete' '+20 UART help\r' >input.txt
if [ "$mode" = panel ] || [ "$pcm" = 1 ]; then
    printf '%s\n' '+0 WAIT_UART 3000 help | echo TEXT' >>input.txt
fi
if [ "$mode" = panel ]; then
    printf '%s\n' '+20 UART fb\r' \
        '+0 WAIT_UART 10000 RCM_FB painted 720x1280' '+20 SNAP panel.rgba' >>input.txt
fi
if [ "$pcm" = 1 ]; then
    printf '%s\n' '+20 UART pcm\r' >>input.txt
fi
ready() {
    LC_ALL=C awk -v mode="$mode" -v profile="$profile" -v pcm="$pcm" '
        /Kernel panic|RCM_INIT rc FAILED|RCM_FB FAIL|RCM_PCM FAIL|exception entry is not modelled/ { failed = 1 }
        /^\[snap\] panel\.rgba/ && painted { captured = 1 }
        /^\[uartB\]/ {
            if (/Memory: [0-9]+K\/[0-9]+K available/) {
                split($0, parts, "K/")
                total = parts[2] + 0
                if (profile == "2g") memory = total > 1900000 && total <= 2097152
                else memory = total > 4000000 && total <= 4194304
            }
            if (/Brought up 1 CPUs|SMP: Total of 1 processors activated/) single = 1
            if (/Brought up 4 CPUs|SMP: Total of 4 processors activated/) quad = 1
            if (/RCM_INIT pid=1/) step = 1
            else if (step == 1 && /rcm# uname/) step = 2
            else if (step == 2 && /Linux [^ ]+ aarch64/) step = 3
            else if (step == 3 && /rcm# cat \/etc\/issue/) step = 4
            else if (step == 4 && /RCM-Emulator ARM64 Linux/) step = 5
            else if (step == 5 && /RCM_INIT rc complete/) step = 6
            else if (step == 6 && /rcm#[[:space:]]*$/) step = 7
            else if (step == 7 && /help \| echo TEXT \| uname \| cat FILE \| halt \| exit/) step = 8
            else if (step == 8 && /RCM_FB painted 720x1280/) painted = 1
            else if (step == 8 && /RCM_PCM complete/) played = 1
        }
        END {
            exit !(!failed && step == 8 && memory && (mode == "smp" ? quad : single) &&
                   (mode != "panel" || captured) && (!pcm || played))
        }
    ' "$LOG"
}

echo "Booting Linux ($mode), log $LOG"
: >"$LOG"
SDL_VIDEODRIVER=dummy RCM_EMU_NO_AUDIO=1 timeout -k 3 "${LIMIT:-600}" \
    "$EMU" "$test_work/boot.bin" --oem erista --dock nintendo --joycon none \
    --input-script input.txt "$@" --load "$PAYLOAD@0x80080000" \
    --load board.dtb@0x83000000 --load initramfs.cpio@0x88000000 >"$LOG" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; rm -rf "$test_work"' EXIT
while ! ready; do
    if ! kill -0 "$pid" 2>/dev/null; then break; fi
    if grep -aqE 'RCM_INIT rc FAILED|RCM_FB FAIL|RCM_PCM FAIL|Kernel panic|exception entry is not modelled' "$LOG"; then break; fi
    sleep 1
done
if ready; then
    if [ "$mode" = panel ]; then
        python3 "$here/check_panel.py" panel.rgba
    fi
    if [ "$pcm" = 1 ]; then
        python3 "$here/check_pcm.py" last_audio.wav
    fi
    echo "  ok    Linux $mode ran uname, cat and a command from UART-B"
    exit 0
fi
echo "  FAIL  Linux $mode did not finish (see $LOG)" >&2
tail -n 20 "$LOG" >&2
exit 1
