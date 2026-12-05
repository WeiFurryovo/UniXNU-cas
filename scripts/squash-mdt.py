#!/usr/bin/env python3
"""Join a Qualcomm split firmware image (NAME.mdt with NAME.b00, NAME.b01, ...) into one .mbn file.

usage: squash-mdt.py DIR/NAME.mdt OUT.mbn

Segment i of the ELF lives in NAME.bNN (NN = i) and goes at its p_offset in the joined file, so the result is the ELF the
split came from: the ELF and program headers at 0, then every segment where its header says. Segments without file bytes
have no piece. Used for the ADSP's adsp.mdt from the modem partition's /image (AdspProbe.cpp reads the joined file); the
firmware itself is never part of the build or the repository, only its SHA-256 in proprietary-files.txt.
"""
import hashlib
import struct
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    mdt, out = Path(sys.argv[1]), Path(sys.argv[2])
    head = mdt.read_bytes()
    if head[:4] != b'\x7fELF' or head[4] not in (1, 2) or head[5] != 1:
        raise SystemExit(f'{mdt}: not a little-endian ELF')
    wide = head[4] == 2
    if wide:
        phoff, = struct.unpack_from('<Q', head, 0x20)
        phentsize, phnum = struct.unpack_from('<HH', head, 0x36)
    else:
        phoff, = struct.unpack_from('<I', head, 0x1c)
        phentsize, phnum = struct.unpack_from('<HH', head, 0x2a)
    segments = []
    for i in range(phnum):
        at = phoff + i * phentsize
        if wide:
            _, _, offset, _, _, filesz = struct.unpack_from('<IIQQQQ', head, at)
        else:
            _, offset, _, _, filesz = struct.unpack_from('<IIIII', head, at)
        segments.append((offset, filesz))
    size = max([len(head)] + [offset + filesz for offset, filesz in segments])
    joined = bytearray(size)
    for i, (offset, filesz) in enumerate(segments):
        if not filesz:
            continue
        piece = mdt.with_suffix(f'.b{i:02d}').read_bytes()
        if len(piece) != filesz:
            raise SystemExit(f'{mdt.stem}.b{i:02d}: {len(piece)} bytes, the program header says {filesz}')
        joined[offset:offset + filesz] = piece
    # The .mdt is the first pieces back to back (the headers, then the hash segment): it must agree with them.
    pieces = b''.join(mdt.with_suffix(f'.b{i:02d}').read_bytes() for i in range(min(2, phnum)) if segments[i][1])
    if head != pieces:
        raise SystemExit(f'{mdt}: not the .b00 and .b01 pieces back to back')
    out.write_bytes(joined)
    out.chmod(0o600)
    print(f'{out}: {len(joined)} bytes, {sum(1 for _, f in segments if f)} of {phnum} segments, '
          f'sha256 {hashlib.sha256(joined).hexdigest()}')


if __name__ == '__main__':
    main()
