#!/usr/bin/env python3
# Wrap workspace/boot.img (gzip(BootShim + UEFI FD) + appended hl3gds.dtb) into
# the Android boot image that lk2nd's "fastboot boot" expects.
# Header layout = the stock SM-N7502 boot.img (N7502XXUANC3): v0 header,
# page 2048, kernel at 0x00008000, ramdisk 0 bytes at 0x02000000, second at
# 0x00f00000, tags at 0x01e00000, empty name/cmdline; id = mkbootimg's SHA-1.
# Usage: python3 scripts/mkbootimg-lk2nd.py <boot.img> <out.img>
import hashlib
import struct
import sys

PAGE = 2048
KERNEL_ADDR = 0x00008000
RAMDISK_ADDR = 0x02000000
SECOND_ADDR = 0x00F00000
TAGS_ADDR = 0x01E00000


def build(kernel):
    sha = hashlib.sha1()
    sha.update(kernel)
    sha.update(struct.pack("<I", len(kernel)))
    sha.update(struct.pack("<I", 0))  # ramdisk
    sha.update(struct.pack("<I", 0))  # second
    hdr = struct.pack("<8s10I", b"ANDROID!", len(kernel), KERNEL_ADDR,
                      0, RAMDISK_ADDR, 0, SECOND_ADDR, TAGS_ADDR, PAGE, 0, 0)
    hdr += b"\0" * 16          # name
    hdr += b"\0" * 512         # cmdline
    hdr += sha.digest().ljust(32, b"\0")
    hdr += b"\0" * 1024        # extra cmdline
    hdr = hdr.ljust(PAGE, b"\0")
    return hdr + kernel + b"\0" * ((-len(kernel)) % PAGE)


def main():
    kernel = open(sys.argv[1], "rb").read()
    if kernel[:3] != b"\x1f\x8b\x08":
        sys.exit("input does not start with a gzip header")
    if kernel.find(b"\xd0\x0d\xfe\xed") < 0:
        sys.exit("no appended device tree found")
    img = build(kernel)
    open(sys.argv[2], "wb").write(img)
    print("wrote %s: %d bytes, kernel %d bytes, sha256 %s" % (
        sys.argv[2], len(img), len(kernel), hashlib.sha256(img).hexdigest()))


if __name__ == "__main__":
    main()
