"""Generate disposable media and independent before/after SHA-256 manifests."""
from hashlib import sha256
from pathlib import Path
from struct import pack
import sys


def partition(tag, written, boot=False):
    data = bytearray(4 * 1024 * 1024 if boot else 4096)
    sectors = list(range(8))
    if boot:
        sectors.append(8191)
    for lba in sectors:
        dirty = written and (lba == 3 or (tag == 1 and lba == 4))
        for word in range(128):
            pos = lba * 512 + 4 * word
            data[pos : pos + 4] = pack("<BHB", word, lba, tag | (0x80 if dirty else 0))
    return data


def images(layout, written):
    gpp = partition(1, written)
    boot0 = partition(2, written, boot=True)
    boot1 = partition(3, written, boot=True)
    yield "card.img", partition(4, written)
    if layout == "combined":
        yield "emmc.img", boot0 + boot1 + gpp
    else:
        yield "boot0", boot0
        yield "boot1", boot1
        if layout == "single":
            yield "gpp.raw", gpp
        elif layout == "split":
            yield "gpp.00", gpp[:2048]
            yield "gpp.01", gpp[2048:]
        else:
            raise ValueError(layout)


for mode, written in (("overlay", False), ("direct", True)):
    with Path(mode + ".sha256").open("x") as manifest:
        for filename, data in images(sys.argv[1], written):
            if not written:
                with Path(filename).open("xb") as image:
                    image.write(data)
            print(sha256(data).hexdigest(), filename, sep="  ", file=manifest)
