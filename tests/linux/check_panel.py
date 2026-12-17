"""Compare the host's raw BGRA capture to the pattern Linux drew via fbdev."""

from pathlib import Path
import hashlib
import sys


path = Path(sys.argv[1])
if path.with_suffix(".meta").read_text().split() != ["720", "1280"]:
    raise SystemExit("  FAIL  expected a 720x1280 panel capture")

pixels = path.read_bytes()
top = bytes.fromhex("0000ffff") * 360 + bytes.fromhex("00ff00ff") * 360
bottom = bytes.fromhex("ff0000ff") * 360 + bytes.fromhex("ffffffff") * 360
if pixels != top * 640 + bottom * 640:
    raise SystemExit(f"  FAIL  Linux panel pixels differ ({hashlib.sha256(pixels).hexdigest()})")
print(f"  ok    Linux fbdev panel scanout ({hashlib.sha256(pixels).hexdigest()})")
