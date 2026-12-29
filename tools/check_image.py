#!/usr/bin/env python3
"""Shows what a firmware image says about itself, and fails when the Edge would refuse it.

    python3 tools/check_image.py [--signed] build/sotreus-edge.bin
"""
import argparse
import hashlib
import struct
import sys
from pathlib import Path

SLOT = 0x200000


def text(b):
    return b.split(b"\0")[0].decode("ascii", "replace")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("image", type=Path)
    p.add_argument("--signed", action="store_true", help="fail when the image is not signed")
    a = p.parse_args()
    img = a.image.read_bytes()
    problems = []
    if len(img) < 320 or img[0] != 0xE9 or struct.unpack_from("<I", img, 32)[0] != 0xABCD5432:
        sys.exit("not an ESP-IDF application image")
    chip = struct.unpack_from("<H", img, 12)[0]
    version, project = text(img[48:80]), text(img[80:112])
    board = text(img[292:320]) if img[288:292] == b"BORD" else None
    signed = len(img) % 4096 == 0 and img[-4096:-4094] == b"\xe7\x02"
    if chip != 9:
        problems.append("not built for the ESP32-S3")
    if project != "sotreus-edge":
        problems.append("project is %r" % project)
    if not board:
        problems.append("the board record is missing (main/edge_http.c, edge_image_board)")
    if len(img) > SLOT:
        problems.append("larger than an update slot")
    if a.signed and not signed:
        problems.append("not signed")
    print("%s %s for %s, %s, %d bytes (%d%% of the update slot)" %
          (project, version, board or "an unnamed board", "signed" if signed else "unsigned", len(img),
           len(img) * 100 // SLOT))
    print("SHA-256 " + hashlib.sha256(img).hexdigest())
    if problems:
        sys.exit("problem: " + "; ".join(problems))


if __name__ == "__main__":
    main()
