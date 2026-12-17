"""Verify the guest's complete 720x1280 scanouts, including unchanged areas."""
from array import array

from check import read_frame


def verify(name, expected):
    width, height, pixels = read_frame(name + ".rgba", name + ".meta")
    if (width, height) != (720, 1280):
        raise SystemExit(f"{name}: unexpected size {width}x{height}")
    if pixels != expected:
        i = next(i for i, pixel in enumerate(pixels) if pixel != expected[i])
        raise SystemExit(
            f"{name}: ({i % width}, {i // width}) is {pixels[i]:08X}, expected {expected[i]:08X}"
        )


def panel(argb):
    return array("I", [argb]) * (720 * 1280)


legacy = panel(0xFF000000)
for y in range(16):
    legacy[720 * y : 720 * y + 16] = array("I", [0xFFCA713B]) * 16
for mode in ("default", "diagnostics"):
    verify(mode + "/legacy", legacy)
print("  ok    diagnostics warn while preserving VIC output and legacy scanout")

for name, argb in (
    ("bypass", 0xFF112233),
    ("enabled", 0xFF442233),
    ("lut", 0xFFAB2233),
    ("disabled", 0xFF112233),
    ("background", 0xFF445566),
):
    verify("colour/" + name, panel(argb))
for name, bg, pixel in (
    ("blend", 0xFF101010, 0xFF807080),
    ("matrix", 0xFF001010, 0xFF007080),
):
    expected = panel(bg)
    expected[0] = pixel
    verify("colour/" + name, expected)
print("  ok    seven queued captures follow continuous and one-shot frames")
print("  ok    palette and signed matrix process the blended window and background")
