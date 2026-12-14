#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Find ELF executables and libraries that a 64 KiB-page kernel cannot load.

usage: check_elf_alignment.py [--page-size BYTES] DIR...

glibc refuses a loadable segment whose p_align is not a multiple of the page
size ("ELF load command alignment not page-aligned"). qc03 and qc04 run
64 KiB-page kernels (*-nvidia-64k), while CI builds the arm64 images on a
4 KiB-page runner, where such a file still loads. Run this inside the image
(it needs only python3): it walks DIR..., reads the program headers of every
regular 64-bit ELF executable or shared object, and exits 1 if any PT_LOAD
segment's alignment is below --page-size (default 65536).
"""
import argparse
import os
import struct
import sys

PT_LOAD = 1
ET_EXEC, ET_DYN = 2, 3


def load_alignments(path):
    """Return the PT_LOAD alignments of a 64-bit ELF executable or shared
    object, or None for anything else."""
    try:
        with open(path, "rb") as f:
            ident = f.read(16)
            if len(ident) < 16 or ident[:4] != b"\x7fELF" or ident[4] != 2:
                return None
            end = "<" if ident[5] == 1 else ">"
            header = f.read(48)
            if len(header) < 48:
                return None
            (e_type, _machine, _version, _entry, e_phoff, _shoff, _flags,
             _ehsize, e_phentsize, e_phnum, _shentsize, _shnum,
             _shstrndx) = struct.unpack(end + "HHIQQQIHHHHHH", header)
            if e_type not in (ET_EXEC, ET_DYN) or e_phentsize < 56:
                return None
            f.seek(e_phoff)
            aligns = []
            for _ in range(e_phnum):
                ph = f.read(e_phentsize)
                if len(ph) < 56:
                    return None
                if struct.unpack(end + "I", ph[:4])[0] == PT_LOAD:
                    aligns.append(struct.unpack(end + "Q", ph[48:56])[0])
            return aligns
    except OSError:
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--page-size", type=int, default=65536)
    parser.add_argument("dirs", nargs="+")
    args = parser.parse_args()
    checked, bad = 0, []
    for top in args.dirs:
        for root, _dirs, files in os.walk(top):
            for name in files:
                path = os.path.join(root, name)
                if os.path.islink(path) or not os.path.isfile(path):
                    continue
                aligns = load_alignments(path)
                if aligns is None:
                    continue
                checked += 1
                if any(a % args.page_size for a in aligns):
                    bad.append((path, min(aligns)))
    for path, align in sorted(bad):
        print(f"{path}: PT_LOAD alignment {align:#x} < {args.page_size:#x}")
    print(f"{checked} ELF files checked under {' '.join(args.dirs)}: "
          f"{len(bad)} not loadable with {args.page_size // 1024} KiB pages")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
