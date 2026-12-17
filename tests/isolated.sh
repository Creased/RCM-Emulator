# Source after setting EMU, PAYLOAD (file or directory) and optionally LOG.
# The emulator loads rcm_emu.ini and opens sd.img from its working directory.
# Keep test logs in their usual locations, but never discover a user's media.
EMU=$(realpath "$EMU") || exit 1
PAYLOAD=$(realpath "$PAYLOAD") || exit 1
if [ -n "${LOG:-}" ]; then
    LOG=$(realpath "$LOG") || exit 1
fi
test_work=$(mktemp -d) || exit 1
test_work=$(realpath "$test_work") || exit 1
trap 'rm -rf "$test_work"' EXIT
cd "$test_work" || exit 1
