#!/usr/bin/env python3
"""Read package/CasLog.c's diagnostic log (sheng-log=1) back through TWRP and decode it.

The phone must be in TWRP with adb up (`fastboot boot` of the recovery image is enough; nothing is flashed). The window is the
last 8192 blocks of userdata; only its first 41 blocks are read, with dd on the partition node, so the source is never written.

  read-cas-log.py --serial 897dea45 --out ../attempts/<name>-log
  read-cas-log.py --image log.bin --out ../attempts/<name>-log

Writes <out>/log.bin (the 41 raw blocks), header.txt, msgbuf.txt and, from header version 7 with lines logged, wifi.txt
(WifiAth11k.c's lines in sequence order). Exit 0 decoded, 2 the read failed, 3 no header there,
4 the header's LBA is not where it was read from.
"""
import argparse
import struct
import subprocess
import sys
from pathlib import Path

BLOCK = 4096
BLOCKS = 41
LINE_FIRST, LINE_SLOTS, LINE_BYTES, LINE_COUNT_AT = 33, 256, 128, 1544
# userdata on this board: LUN0, first LBA 0x2c0000, last 0x3b4b7fa (4096-byte LBAs). The log is its last 8192 blocks.
PART_FIRST, PART_LAST, LOG_BLOCKS = 0x2c0000, 0x3b4b7fa, 8192
LOG_FIRST = PART_LAST + 1 - LOG_BLOCKS
# Header version 2 carried 64 Wi-Fi words, version 3 80, version 4 112, version 5 144, version 6 176; version 7 adds the
# Wi-Fi line count behind the rows (LINE_COUNT_AT) and the lines in blocks 33..40.
HEADERS = {2: struct.Struct('<8sIIQQII32I64I'), 3: struct.Struct('<8sIIQQII32I80I'),
           4: struct.Struct('<8sIIQQII32I112I'), 5: struct.Struct('<8sIIQQII32I144I'),
           6: struct.Struct('<8sIIQQII32I176I'), 7: struct.Struct('<8sIIQQII32I176I')}


def read_adb(serial, path):
    adb = ['adb'] + (['-s', serial] if serial else [])
    remote = '/tmp/cas-log.bin'
    skip = LOG_FIRST - PART_FIRST
    run = lambda *cmd: subprocess.run(adb + list(cmd), stdin=subprocess.DEVNULL, timeout=60).returncode
    if run('shell', f'dd if=/dev/block/by-name/userdata of={remote} bs={BLOCK} skip={skip} count={BLOCKS}'):
        return False
    ok = run('pull', remote, str(path)) == 0
    run('shell', f'rm -f {remote}')
    return ok


def text(raw):
    return raw.split(b'\0', 1)[0].decode('ascii', 'replace')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--serial')
    parser.add_argument('--image')
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    raw_path = out / 'log.bin'
    if args.image:
        raw_path.write_bytes(Path(args.image).read_bytes())
    elif not read_adb(args.serial, raw_path):
        print('read failed', file=sys.stderr)
        return 2
    data = raw_path.read_bytes()
    if len(data) < BLOCKS * BLOCK or data[:8] != b'CASLOG01':
        print('no CASLOG01 header in the window', file=sys.stderr)
        return 3
    version = struct.unpack_from('<I', data, 8)[0]
    if version not in HEADERS:
        print(f'unknown header version {version}', file=sys.stderr)
        return 3
    header = HEADERS[version]
    fields = header.unpack_from(data, 0)
    magic, version, sequence, uptime, first, msg_bytes, wifi_step = fields[:7]
    wifi_state, wifi_s2 = fields[7:39], fields[39:]
    rows_at = header.size
    rows = [text(data[rows_at + 48 * i:rows_at + 48 * (i + 1)]) for i in range(14)]
    lines = [f'version {version} sequence {sequence} uptime {uptime / 1e9:.1f} s first_lba {first:#x} msg_bytes {msg_bytes}',
             f'wifi step {struct.unpack("<i", struct.pack("<I", wifi_step))[0]}',
             'wifi state ' + ' '.join(f'{v:x}' for v in wifi_state),
             'wifi s2    ' + ' '.join(f'{v:x}' for v in wifi_s2),
             'banner:'] + [f'  {i:2} {r}' for i, r in enumerate(rows[:11]) if r] + \
            ['wifi rows:'] + [f'  {r}' for r in rows[11:] if r]
    (out / 'header.txt').write_text('\n'.join(lines) + '\n')
    (out / 'msgbuf.txt').write_bytes(data[BLOCK:BLOCK + msg_bytes])
    if version >= 7:
        count = struct.unpack_from('<I', data, LINE_COUNT_AT)[0]
        lines.append(f'wifi lines {count}')
        (out / 'header.txt').write_text('\n'.join(lines) + '\n')
        slots = [text(data[LINE_FIRST * BLOCK + LINE_BYTES * i:LINE_FIRST * BLOCK + LINE_BYTES * (i + 1)]) for i in range(LINE_SLOTS)]
        kept = sorted((int(s.split(' ', 1)[0]), s) for s in slots if s and s.split(' ', 1)[0].isdigit())
        (out / 'wifi.txt').write_text(''.join(s + '\n' for _, s in kept))
    print('\n'.join(lines))
    if first != LOG_FIRST:
        print(f'header LBA {first:#x} is not the window read ({LOG_FIRST:#x})', file=sys.stderr)
        return 4
    return 0


if __name__ == '__main__':
    sys.exit(main())
