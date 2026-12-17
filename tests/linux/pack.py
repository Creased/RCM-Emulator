"""Build a deterministic Linux newc archive without cpio or host device nodes."""

from pathlib import Path
import stat
import sys


def archive(init):
    out = bytearray()
    inode = 0

    def append(data):
        out.extend(data)
        out.extend(bytes(-len(out) % 4))

    def entry(name, mode, data=b"", device=(0, 0)):
        nonlocal inode
        inode += 1
        path = name.encode("ascii") + b"\0"
        links = 2 if stat.S_ISDIR(mode) else 1
        fields = (inode, mode, 0, 0, links, 0, len(data), 0, 0, *device, len(path), 0)
        header = "070701" + "".join(f"{v:08x}" for v in fields)
        append(header.encode("ascii") + path)
        append(data)

    for name in ("dev", "proc", "sys", "etc"):
        entry(name, stat.S_IFDIR | 0o755)
    entry("dev/console", stat.S_IFCHR | 0o600, device=(5, 1))
    entry("dev/kmsg", stat.S_IFCHR | 0o600, device=(1, 11))
    entry("dev/fb0", stat.S_IFCHR | 0o600, device=(29, 0))
    entry("etc/issue", stat.S_IFREG | 0o644, b"RCM-Emulator ARM64 Linux\n")
    entry("etc/rc", stat.S_IFREG | 0o644, b"uname\ncat /etc/issue\n")
    entry("init", stat.S_IFREG | 0o755, init)
    entry("TRAILER!!!", 0)
    out.extend(bytes(-len(out) % 512))
    return out


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: pack.py INIT OUTPUT.cpio")
    Path(sys.argv[2]).write_bytes(archive(Path(sys.argv[1]).read_bytes()))
