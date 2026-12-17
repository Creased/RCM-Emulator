"""Verify the Linux ALSA smoke fixture's interleaved stereo DMA capture."""

import hashlib
import struct
import sys
import wave


PERIOD_FRAMES = 1024
PLAYED_FRAMES = 3 * PERIOD_FRAMES
FRAME_BYTES = 4
expected = b"".join(
    struct.pack("<hh", ((i * 23) & 0x3FFF) - 8192, 8192 - ((i * 17) & 0x3FFF))
    for i in range(PLAYED_FRAMES)
)

try:
    with wave.open(sys.argv[1], "rb") as capture:
        params = capture.getparams()
        samples = capture.readframes(params.nframes)
except (OSError, EOFError, wave.Error) as err:
    raise SystemExit(f"  FAIL  reading Linux PCM capture: {err}") from err

if (params.nchannels, params.sampwidth, params.framerate) != (2, 2, 48000):
    raise SystemExit(f"  FAIL  expected 48 kHz stereo S16_LE, got {params}")
if len(samples) != FRAME_BYTES * params.nframes or not samples.startswith(expected):
    raise SystemExit(f"  FAIL  Linux PCM samples differ ({hashlib.sha256(samples).hexdigest()})")

# DMA may advance a partial period before Linux services the last period IRQ.
# Accept the extra bytes only if they contain silence from the unused tail.
padding = samples[len(expected):]
if len(padding) >= FRAME_BYTES * PERIOD_FRAMES or any(padding):
    raise SystemExit(f"  FAIL  unexpected PCM trailing data ({len(padding)} bytes)")
print(f"  ok    {PLAYED_FRAMES} Linux PCM frames at 48 kHz ({hashlib.sha256(expected).hexdigest()})")
