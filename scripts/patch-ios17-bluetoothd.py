#!/usr/bin/env python3
"""Patch iPadOS 17.7.11 (21H461) arm64 bluetoothd in-place for QCA6390 H4 and update its ad-hoc CodeDirectory.

Usage:
  patch-ios17-bluetoothd.py INPUT_BLUETOOTHD OUTPUT_BLUETOOTHD [--report REPORT.json]

All patches are 100% in-place within __TEXT (no new segments, no dylib injection, no file growth),
so the Mach-O header, UUID, LC_CODE_SIGNATURE bounds, identifier ("com.apple.bluetoothd"),
requirements, and XML/DER entitlements are preserved byte-for-byte. Only the modified 4 KiB
CodeDirectory page hashes are recomputed, yielding a new 20-byte CDHash for the owner trust cache.
"""
import argparse
import hashlib
import json
import struct
import sys
from pathlib import Path

EXPECTED_SHA256 = '3f1e4493ea6a76976625f7af58a8f330c0c90d82d9020b11110b4f3f5b758df4'
EXPECTED_UUID = '0f836381d07b36e49dbb8a44782b9c14'
TEXT_BASE = 0x100000000
PAGE_SIZE = 4096


def enc_b(src_va: int, dst_va: int) -> int:
    diff = dst_va - src_va
    assert diff % 4 == 0 and -(1 << 27) <= diff < (1 << 27), f'branch out of range: {src_va:#x} -> {dst_va:#x}'
    return 0x14000000 | ((diff >> 2) & 0x03FFFFFF)


def enc_bl(src_va: int, dst_va: int) -> int:
    diff = dst_va - src_va
    assert diff % 4 == 0 and -(1 << 27) <= diff < (1 << 27), f'bl out of range: {src_va:#x} -> {dst_va:#x}'
    return 0x94000000 | ((diff >> 2) & 0x03FFFFFF)


# (va, expected_old_word, new_word, description)
PATCHES = [
    # 1. Optional HCI 0x0c5b (WriteDefaultErroneousDataReporting) & init callback tolerance:
    #    QCA6390 clears Supported Commands byte[18] bit 3 (0x0c5b), causing stock bluetoothd to call
    #    CHAIN_FAIL (0x10023e254) and _exit(1). Advance via CHAIN_NEXT (0x10023e1f0) instead.
    (0x100184110, 0x9402E851, enc_bl(0x100184110, 0x10023E1F0), '0c5b: CHAIN_FAIL -> CHAIN_NEXT'),
    (0x100184D4C, 0xAA1303E0, 0xAA1F03E0, 'initCmdWriteErroneousDataReportingCB: ignore controller status'),
    (0x100184C60, 0xAA1303E0, 0xAA1F03E0, 'initCmdHostBufferSizeCB: ignore controller status'),
    #    Skip HCI 0x204a (LE Read Periodic Advertiser List Size) during init: per BT 5.x Core Spec
    #    Vol 4 Part E §3.1.1, sending any extended-LE command (including 0x204a) locks QCA6390 into
    #    extended mode and makes it reject subsequent legacy LE commands (0x2007, 0x200b, 0x200c)
    #    with 0x0c (Command Disallowed).
    (0x100183B04, 0x34000169, enc_b(0x100183B04, 0x100183B30), 'skip 0x204a ReadPeriodicAdvListSize (keep legacy LE mode)'),

    # 2. Controller chipType = 0 routing:
    #    Force chipType = 0 in Controller constructors (0x1002d4680 / 0x1002d505c). This skips
    #    Broadcom/ACI registerVendor, leaves VENDOR_OPS zeroed (and VENDOR_CHIP at stock 0xffff),
    #    and makes extended-LE capability getters return 0 so LE scan/adv use standard legacy HCI
    #    commands (0x200b/0x200c, 0x2006/0x200a) without Apple VSC extensions.
    (0x1002D4698, 0xAA0103F4, 0xAA1F03F4, 'Controller ctor A: chipType = 0'),
    (0x1002D506C, 0xAA0103F4, 0xAA1F03F4, 'Controller ctor B: chipType = 0'),

    # 3. H4 pre-stop NULL jump fix:
    #    H4 transport table (0x100925708) has type=1 and +0x60=NULL; stock pre-stop jumps to [x8+0x60].
    (0x10015F238, 0xD0003E28, 0xD65F03C0, 'H4 pre-stop: return cleanly without NULL br'),

    # 4. _refreshLeAddressHelper fallback:
    #    When falling back to a non-resolvable address, branch to bl 0x10018c08c instead of skipping it.
    (0x10020EDF0, 0x17FFFF8C, enc_b(0x10020EDF0, 0x10020EC1C), '_refreshLeAddressHelper fallback: drain pending ops'),

    # 5. Volatile root-key fallback when keychain returns -0x84e3 or rejects writes:
    #    Preserves normal keychain read/write when available; falls back to in-memory keys instead of
    #    returning 0x82 (which restarts/crashes bluetoothd via brk #1).
    (0x10062E0AC, 0x54000121, enc_b(0x10062E0AC, 0x10062E0D0), 'readRootKeys IR read -0x84e3 -> generate'),
    (0x10062E114, 0x340001A0, enc_b(0x10062E114, 0x10062E148), 'readRootKeys IR write -> continue'),
    (0x10062E168, 0x54000121, enc_b(0x10062E168, 0x10062E18C), 'readRootKeys ER read -0x84e3 -> generate'),
    (0x10062E1CC, 0x340001A0, enc_b(0x10062E1CC, 0x10062E200), 'readRootKeys ER write -> continue'),
    (0x10062E224, 0x54000121, enc_b(0x10062E224, 0x10062E248), 'readRootKeys ECDH priv read -0x84e3 -> generate'),
    (0x10062E278, 0x54000321, enc_b(0x10062E278, 0x10062E2DC), 'readRootKeys ECDH pub read -0x84e3 -> generate'),
    (0x10062E34C, 0x34000880, enc_b(0x10062E34C, 0x10062E45C), 'readRootKeys ECDH priv write 1 -> continue'),
    (0x10062E46C, 0x34FFF400, enc_b(0x10062E46C, 0x10062E2EC), 'readRootKeys ECDH pub write 1 -> continue'),
    (0x10062E514, 0x340003C0, enc_b(0x10062E514, 0x10062E58C), 'readRootKeys ECDH priv write 2 -> continue'),
    (0x10062E59C, 0x34FFEA80, enc_b(0x10062E59C, 0x10062E2EC), 'readRootKeys ECDH pub write 2 -> continue'),
    (0x10062E30C, 0x540006E1, enc_b(0x10062E30C, 0x10062E3E8), 'readRootKeys CloudNonce read -0x84e3 -> generate'),
    (0x10062E428, 0x34000340, enc_b(0x10062E428, 0x10062E490), 'readRootKeys CloudNonce write -> continue'),
    (0x10062E5CC, 0x350017C0, 0xD503201F, 'readRootKeys store check: nop (avoid brk #1)'),
    (0x10062E604, 0x54000121, enc_b(0x10062E604, 0x10062E628), 'readRootKeys StaticAddr read -0x84e3 -> generate'),
    (0x10062E674, 0x34000360, enc_b(0x10062E674, 0x10062E6E0), 'readRootKeys StaticAddr write -> continue'),
    (0x10062D6EC, 0x54000161, enc_b(0x10062D6EC, 0x10062D718), 'readNonConn addr read -0x84e3 -> generate'),
    (0x10062D78C, 0x54000161, enc_b(0x10062D78C, 0x10062D7B8), 'readNonConn root read -0x84e3 -> generate'),
    (0x10062D8C8, 0x340001A0, enc_b(0x10062D8C8, 0x10062D8FC), 'genNonConn addr write -> continue'),
    (0x10062D994, 0x340001A0, enc_b(0x10062D994, 0x10062D9C8), 'genNonConn root write -> continue'),
]


def parse_macho(data: bytes):
    magic, cputype, cpusubtype, _, ncmds = struct.unpack_from('<IIIII', data, 0)
    assert magic == 0xFEEDFACF, f'not 64-bit Mach-O: {magic:#x}'
    assert cputype == 0x0100000C and cpusubtype == 0, f'unexpected arch: {cputype:#x}/{cpusubtype:#x}'
    at = 32
    sig = uuid_hex = info_plist = text_end = None
    for _ in range(ncmds):
        cmd, sz = struct.unpack_from('<II', data, at)
        if cmd == 0x1B:
            uuid_hex = data[at + 8:at + 24].hex()
        elif cmd == 0x1D:
            sig = struct.unpack_from('<II', data, at + 8)
        elif cmd == 0x19:
            name = data[at + 8:at + 24].rstrip(b'\0')
            vmaddr, _, fileoff, filesize = struct.unpack_from('<QQQQ', data, at + 24)
            if name == b'__TEXT':
                assert vmaddr == TEXT_BASE and fileoff == 0
                text_end = filesize
            nsects = struct.unpack_from('<I', data, at + 64)[0]
            for j in range(nsects):
                s_at = at + 72 + j * 80
                if data[s_at:s_at + 16].rstrip(b'\0') == b'__info_plist':
                    sec_sz = struct.unpack_from('<Q', data, s_at + 40)[0]
                    sec_off = struct.unpack_from('<I', data, s_at + 48)[0]
                    info_plist = (sec_off, sec_sz)
        at += sz
    assert sig and uuid_hex and info_plist and text_end
    return sig, uuid_hex, info_plist, text_end


def resign_in_place(buf: bytearray, sig: tuple[int, int], info_plist: tuple[int, int]):
    sig_off, sig_sz = sig
    sb_magic, sb_len, sb_cnt = struct.unpack_from('>III', buf, sig_off)
    assert sb_magic == 0xFADE0CC0 and sb_len <= sig_sz
    slots = {}
    for i in range(sb_cnt):
        stype, soff = struct.unpack_from('>II', buf, sig_off + 12 + 8 * i)
        bmagic, blen = struct.unpack_from('>II', buf, sig_off + soff)
        slots[stype] = (sig_off + soff, bmagic, blen)
    assert 0 in slots and 2 in slots and 5 in slots and 7 in slots and 0x10000 in slots
    cd_off, cd_magic, cd_len = slots[0]
    assert cd_magic == 0xFADE0C02
    (magic, length, version, flags, hash_off, ident_off, nspecial, ncode, code_limit,
     hash_size, hash_type, _platform, page_shift) = struct.unpack_from('>IIIIIIIII4B', buf, cd_off)
    assert magic == 0xFADE0C02 and length == cd_len and version == 0x20400
    assert flags == 0x2, f'expected ad-hoc flags 0x2, got {flags:#x}'
    assert hash_size == 32 and hash_type == 2 and (1 << page_shift) == PAGE_SIZE
    assert code_limit == sig_off and ncode == (code_limit + PAGE_SIZE - 1) // PAGE_SIZE
    assert nspecial == 7

    ident_end = buf.index(0, cd_off + ident_off)
    ident = bytes(buf[cd_off + ident_off:ident_end]).decode()
    assert ident == 'com.apple.bluetoothd', f'unexpected ident: {ident!r}'

    # Verify unchanged special slots
    ip_off, ip_sz = info_plist
    expected_specials = {
        1: hashlib.sha256(bytes(buf[ip_off:ip_off + ip_sz])).digest(),
        2: hashlib.sha256(bytes(buf[slots[2][0]:slots[2][0] + slots[2][2]])).digest(),
        3: bytes(32),
        4: bytes(32),
        5: hashlib.sha256(bytes(buf[slots[5][0]:slots[5][0] + slots[5][2]])).digest(),
        6: bytes(32),
        7: hashlib.sha256(bytes(buf[slots[7][0]:slots[7][0] + slots[7][2]])).digest(),
    }
    for s_idx, exp in expected_specials.items():
        pos = cd_off + hash_off - s_idx * 32
        assert bytes(buf[pos:pos + 32]) == exp, f'special slot -{s_idx} mismatch'

    # Recompute all code page hashes
    updated_pages = []
    for p in range(ncode):
        start = p * PAGE_SIZE
        end = min(start + PAGE_SIZE, code_limit)
        digest = hashlib.sha256(bytes(buf[start:end])).digest()
        pos = cd_off + hash_off + p * 32
        if bytes(buf[pos:pos + 32]) != digest:
            buf[pos:pos + 32] = digest
            updated_pages.append(p)

    # Self-verify every page hash and special slot
    for p in range(ncode):
        start = p * PAGE_SIZE
        end = min(start + PAGE_SIZE, code_limit)
        pos = cd_off + hash_off + p * 32
        assert bytes(buf[pos:pos + 32]) == hashlib.sha256(bytes(buf[start:end])).digest()

    cdhash = hashlib.sha256(bytes(buf[cd_off:cd_off + cd_len])).digest()[:20]
    return ident, cdhash, updated_pages


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('input', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--report', type=Path)
    args = ap.parse_args()

    raw = args.input.read_bytes()
    in_sha = hashlib.sha256(raw).hexdigest()
    assert in_sha == EXPECTED_SHA256, f'input sha256 mismatch: {in_sha} != {EXPECTED_SHA256}'

    sig, uuid_hex, info_plist, text_end = parse_macho(raw)
    assert uuid_hex == EXPECTED_UUID, f'UUID mismatch: {uuid_hex}'

    buf = bytearray(raw)
    applied = []
    for va, old_word, new_word, desc in PATCHES:
        off = va - TEXT_BASE
        assert 0 <= off < text_end - 4, f'VA outside __TEXT: {va:#x}'
        got = struct.unpack_from('<I', buf, off)[0]
        assert got == old_word, f'at {va:#x} ({desc}): got {got:#010x}, expected {old_word:#010x}'
        struct.pack_into('<I', buf, off, new_word)
        applied.append({'va': f'{va:#x}', 'old': f'{old_word:#010x}', 'new': f'{new_word:#010x}', 'desc': desc})

    ident, cdhash, updated_pages = resign_in_place(buf, sig, info_plist)

    # Sanity: ensure the only pages whose code hash changed are pages containing PATCHES
    patch_pages = sorted({(va - TEXT_BASE) // PAGE_SIZE for va, _, _, _ in PATCHES})
    assert updated_pages == patch_pages, f'updated pages {updated_pages} != patch pages {patch_pages}'

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(bytes(buf))
    args.output.chmod(0o755)

    out_sha = hashlib.sha256(bytes(buf)).hexdigest()
    report = {
        'identifier': ident,
        'uuid': uuid_hex,
        'input_sha256': in_sha,
        'output_sha256': out_sha,
        'cdhash': cdhash.hex(),
        'bytes': len(buf),
        'patch_count': len(applied),
        'updated_pages': updated_pages,
        'patches': applied,
    }
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'patches'}, indent=2))


if __name__ == '__main__':
    main()
